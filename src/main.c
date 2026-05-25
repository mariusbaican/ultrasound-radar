#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <math.h>
#include <string.h>

// ---------------------------------------------------------
// Pin Definitions
// ---------------------------------------------------------
// OLED SPI Pins (PORTB & PORTD)
#define OLED_MOSI  PB3  // D11
#define OLED_SCK   PB5  // D13
#define OLED_CS    PB2  // D10
#define OLED_DC    PB0  // D8
#define OLED_RST   PD7  // D7

// HC-SR04 Pins (PORTD)
#define TRIG_PIN   PD2  // D2
#define ECHO_PIN   PD3  // D3 (INT1)

// Servo Pin (PORTB)
#define SERVO_PIN  PB1  // D9 (OC1A)

// ---------------------------------------------------------
// Display Configuration
// ---------------------------------------------------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
uint8_t display_buffer[1024];

// Radar Configuration
const uint8_t maxDistance = 40; 
const uint8_t radarRadius = 63;
const uint8_t originX = 64; 
const uint8_t originY = 63; 

uint8_t distanceHistory[181];

// Interrupt Variables
volatile uint8_t echo_flag = 0;
volatile uint8_t pulse_width = 0;

// ---------------------------------------------------------
// Hardware Initialization
// ---------------------------------------------------------
void SPI_Init(void) {
    DDRB |= (1 << OLED_MOSI) | (1 << OLED_SCK) | (1 << OLED_CS) | (1 << OLED_DC);
    DDRD |= (1 << OLED_RST);
    
    // Enable SPI, Master, set clock rate fck/2 (8 MHz)
    SPCR = (1 << SPE) | (1 << MSTR);
    SPSR = (1 << SPI2X);
}

void SPI_Write(uint8_t data) {
    SPDR = data;
    while (!(SPSR & (1 << SPIF)));
}

void OLED_Command(uint8_t cmd) {
    PORTB &= ~(1 << OLED_DC); // Command mode
    PORTB &= ~(1 << OLED_CS); // Select OLED
    SPI_Write(cmd);
    PORTB |= (1 << OLED_CS);  // Deselect OLED
}

void OLED_Data(uint8_t data) {
    PORTB |= (1 << OLED_DC);  // Data mode
    PORTB &= ~(1 << OLED_CS); // Select OLED
    SPI_Write(data);
    PORTB |= (1 << OLED_CS);  // Deselect OLED
}

void OLED_Init(void) {
    // Hardware Reset
    PORTD &= ~(1 << OLED_RST);
    _delay_ms(10);
    PORTD |= (1 << OLED_RST);
    _delay_ms(10);

    // SSD1306 Standard Initialization Sequence
    OLED_Command(0xAE); // Display OFF
    OLED_Command(0x20); // Set Memory Addressing Mode
    OLED_Command(0x00); // Horizontal Addressing Mode
    OLED_Command(0xB0); // Set Page Start Address for Page Addressing Mode
    OLED_Command(0xC8); // Set COM Output Scan Direction
    OLED_Command(0x00); // Set low column address
    OLED_Command(0x10); // Set high column address
    OLED_Command(0x40); // Set start line address
    OLED_Command(0x81); // Set contrast control register
    OLED_Command(0x8F);
    OLED_Command(0xA1); // Set segment re-map
    OLED_Command(0xA6); // Set normal display
    OLED_Command(0xA8); // Set multiplex ratio
    OLED_Command(0x3F);
    OLED_Command(0xA4); // Output RAM to Display
    OLED_Command(0xD3); // Set display offset
    OLED_Command(0x00);
    OLED_Command(0xD5); // Set display clock divide ratio/oscillator frequency
    OLED_Command(0x80);
    OLED_Command(0xD9); // Set pre-charge period
    OLED_Command(0x22);
    OLED_Command(0xDA); // Set com pins hardware configuration
    OLED_Command(0x12);
    OLED_Command(0xDB); // Set vcomh
    OLED_Command(0x20);
    OLED_Command(0x8D); // Set DC-DC enable
    OLED_Command(0x14);
    OLED_Command(0xAF); // Display ON
}

void Servo_Init(void) {
    DDRB |= (1 << SERVO_PIN); // Set PB1 as output

    // Configure Timer1 for Fast PWM, TOP = ICR1
    TCCR1A = (1 << COM1A1) | (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11); // Prescaler 8 -> 2MHz clock
    
    // 2MHz / 50Hz (20ms period) = 40000 ticks. Zero-indexed = 39999
    ICR1 = 39999;
}

void Servo_SetAngle(uint8_t angle) {
    // Standard mapping: 1ms (2000 ticks) to 2ms (4000 ticks)
    // Extended mapping for 0-180 usually spans ~0.5ms to 2.4ms (1000 to 4800 ticks)
    if (angle > 180) angle = 180;
    uint16_t ticks = 1000 + ((uint32_t)angle * 3800) / 180;
    OCR1A = ticks;
}

void Sonar_Init(void) {
    DDRD |= (1 << TRIG_PIN);  // Output
    DDRD &= ~(1 << ECHO_PIN); // Input
    
    // Configure INT1 to trigger on any logical change
    EICRA |= (1 << ISC11) | (1 << ISC10); // Rising edge triggers INT1 initially
    EIMSK |= (1 << INT1);                 // Enable INT1
}

// ---------------------------------------------------------
// Interrupt Service Routine for HC-SR04
// ---------------------------------------------------------
ISR(INT1_vect) {
    if (PIND & (1 << ECHO_PIN)) {
        // Rising edge detected: Start Timer2
        TCNT2 = 0;
        // Prescaler 1024 -> 1 tick = 64us (at 16MHz)
        TCCR2B = (1 << CS22) | (1 << CS21) | (1 << CS20);
        // Reconfigure INT1 for falling edge
        EICRA &= ~(1 << ISC10); 
    } else {
        // Falling edge detected: Stop Timer2 and capture value
        TCCR2B = 0;
        pulse_width = TCNT2;
        echo_flag = 1;
        // Reconfigure INT1 for rising edge for next trigger
        EICRA |= (1 << ISC10); 
    }
}

// ---------------------------------------------------------
// Graphics Functions
// ---------------------------------------------------------
void OLED_Update(void) {
    for (uint8_t page = 0; page < 8; page++) {
        OLED_Command(0xB0 + page);
        OLED_Command(0x00);
        OLED_Command(0x10);
        
        PORTB |= (1 << OLED_DC);
        PORTB &= ~(1 << OLED_CS);
        for (uint8_t col = 0; col < 128; col++) {
            SPI_Write(display_buffer[page * 128 + col]);
        }
        PORTB |= (1 << OLED_CS);
    }
}

void OLED_Clear(void) {
    memset(display_buffer, 0, sizeof(display_buffer));
}

void OLED_DrawPixel(int16_t x, int16_t y) {
    if (x >= 0 && x < SCREEN_WIDTH && y >= 0 && y < SCREEN_HEIGHT) {
        display_buffer[x + (y / 8) * SCREEN_WIDTH] |= (1 << (y & 7));
    }
}

void OLED_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
    int16_t dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int16_t dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int16_t err = dx + dy, e2;

    while (1) {
        OLED_DrawPixel(x0, y0);
        if (x0 == x1 && y0 == y1) break;
        e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void OLED_DrawCircle(int16_t x0, int16_t y0, int16_t r) {
    int16_t f = 1 - r;
    int16_t ddF_x = 1;
    int16_t ddF_y = -2 * r;
    int16_t x = 0;
    int16_t y = r;

    OLED_DrawPixel(x0, y0 + r);
    OLED_DrawPixel(x0, y0 - r);
    OLED_DrawPixel(x0 + r, y0);
    OLED_DrawPixel(x0 - r, y0);

    while (x < y) {
        if (f >= 0) {
            y--;
            ddF_y += 2;
            f += ddF_y;
        }
        x++;
        ddF_x += 2;
        f += ddF_x;

        OLED_DrawPixel(x0 + x, y0 + y);
        OLED_DrawPixel(x0 - x, y0 + y);
        OLED_DrawPixel(x0 + x, y0 - y);
        OLED_DrawPixel(x0 - x, y0 - y);
        OLED_DrawPixel(x0 + y, y0 + x);
        OLED_DrawPixel(x0 - y, y0 + x);
        OLED_DrawPixel(x0 + y, y0 - x);
        OLED_DrawPixel(x0 - y, y0 - x);
    }
}

// ---------------------------------------------------------
// Core Logic
// ---------------------------------------------------------
uint8_t GetDistance(void) {
    echo_flag = 0;
    
    // Send 10us trigger pulse
    PORTD &= ~(1 << TRIG_PIN);
    _delay_us(2);
    PORTD |= (1 << TRIG_PIN);
    _delay_us(10);
    PORTD &= ~(1 << TRIG_PIN);

    // Wait for interrupt to flag completion, with rudimentary timeout
    uint16_t timeout = 0;
    while (!echo_flag && timeout < 30000) {
        _delay_us(1);
        timeout++;
    }

    if (!echo_flag) return maxDistance;

    // Convert timer ticks to distance in cm
    // 1 tick = 64us. Distance = (ticks * 64) / 58 = ticks * 1.103
    uint8_t distance = (pulse_width * 11) / 10;
    
    if (distance > maxDistance) return maxDistance;
    return distance;
}

void DrawRadar(uint8_t currentAngle) {
    OLED_Clear();
    OLED_DrawCircle(originX, originY, radarRadius);

    for (uint8_t i = 10; i <= 170; i += 2) {
        uint8_t d = distanceHistory[i];
        if (d < maxDistance) {
            // Map the physical distance to screen pixels
            uint8_t mappedStart = (uint16_t)d * radarRadius / maxDistance;
            
            // Draw 3 adjacent lines to create a solid wedge without a fillPolygon algorithm
            for (float offset = -1.0; offset <= 1.0; offset += 0.5) {
                float radian = (i + offset) * M_PI / 180.0;
                int16_t innerX = originX - mappedStart * cos(radian);
                int16_t innerY = originY - mappedStart * sin(radian);
                int16_t outerX = originX - radarRadius * cos(radian);
                int16_t outerY = originY - radarRadius * sin(radian);
                
                OLED_DrawLine(innerX, innerY, outerX, outerY);
            }
        }
    }

    // Draw the active sweep line
    float currentRadian = currentAngle * M_PI / 180.0;
    int16_t lineX = originX - radarRadius * cos(currentRadian);
    int16_t lineY = originY - radarRadius * sin(currentRadian);
    OLED_DrawLine(originX, originY, lineX, lineY);

    OLED_Update();
}

int main(void) {
    // System Init
    SPI_Init();
    OLED_Init();
    Servo_Init();
    Sonar_Init();
    
    // Enable Global Interrupts
    sei();

    // Initialize distance array
    for (uint8_t i = 0; i <= 180; i++) {
        distanceHistory[i] = maxDistance;
    }

    OLED_Clear();
    OLED_Update();

    while (1) {
        // Forward Sweep (Restricted angle to prevent physical servo stalling)
        for (uint8_t pos = 10; pos <= 170; pos += 2) {
            Servo_SetAngle(pos);
            _delay_ms(30);
            distanceHistory[pos] = GetDistance();
            DrawRadar(pos);
        }
        
        // Mechanical Return
        Servo_SetAngle(10);
        _delay_ms(500); 
    }
    
    return 0;
}