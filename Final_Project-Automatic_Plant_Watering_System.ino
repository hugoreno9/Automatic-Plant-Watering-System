/* CPE 301 - Final Project, Part 3
   Automatic Plant Watering System
   Hugo Martinez

   D2: ON (external interrupt)   D22: relay 1   D23: relay 2
   D25: OFF   D26: RESET   D27: MANUAL (buttons to GND)
   D28: green IDLE   D29: yellow ERROR   D30: red OFF   D31: blue ACTIVE
   D32: LCD D6   D33: LCD D7   D34: LCD D4   D35: LCD D5
   D36: LCD RS   D37: LCD E   LCD RW and V0: GND
   A0: sensor 1   A15: sensor 2   D20: SDA   D21: SCL (DS1307)
   Relays are active LOW; LEDs are active HIGH.
*/
#include <Arduino.h>
#include <avr/interrupt.h>
#include <stdio.h>
#include <string.h>

// ---------------- Configuration ----------------
const int DRY[2] = {192, 192};
const int WET[2] = {215, 215};
const int MOISTURE_LIMIT = 40;
// Approximate electrical plausibility limits, NOT moisture calibration limits.
const unsigned int ADC_MIN_VALID = 5;
const unsigned int ADC_MAX_VALID = 650;
const unsigned long SAMPLE_MS = 1000UL;
const unsigned long REPORT_MS = 60000UL;
const unsigned long WATER_MS = 10000UL;
const unsigned long SOAK_MS = 60000UL;
const unsigned long PUMP_GAP_MS = 2000UL;
unsigned long lastPumpStop = 0;
bool pumpGap = false;
const unsigned long DEBOUNCE_MS = 25UL;
const uint8_t RELAYS = 0x03;
const uint8_t LCD_RS = 0x02;
const uint8_t LCD_E = 0x01;
const uint8_t RTC_ADDRESS = 0x68;

enum State { OFF, IDLE, ACTIVE, ERROR };
State state = OFF;
volatile bool startIRQ = false;
bool startPending = false;
bool offRequested = false;
bool offLow = false;
unsigned long offLowSince = 0;
unsigned long startEdge = 0;

unsigned int raw[2] = {0, 0};
int moisture[2] = {0, 0};
bool valid[2] = {false, false};
bool sampled = false;
unsigned long lastSample = 0, lastReport = 0, pumpStarted = 0;
unsigned long lastWatered[2] = {0, 0};
bool cooling[2] = {false, false};
int8_t runningPlant = -1;
int8_t manualQueued = -1;
uint8_t manualNext = 0, autoNext = 0;
bool refreshDisplay = true, reportNow = false;

struct Button {
    uint8_t mask;
    bool rawPressed;
    bool stablePressed;
    unsigned long changed;
};
Button resetButton = {0x10, false, false, 0};
Button manualButton = {0x20, false, false, 0};

struct DateTime {
    unsigned int year;
    uint8_t month, day, hour, minute, second;
};

// Explicit prototypes for functions using custom types.
bool buttonPressed(Button &button, unsigned long now);
bool validDate(const DateTime &dt);
bool RTCread(DateTime &dt);
bool RTCset(const DateTime &dt);
void changeState(State next);
const char *stateName(State s);
void onStartISR();
void updateLEDs();
void startPump(uint8_t plant);
void stopPump();
void ADCinit();
unsigned int ADCread(uint8_t channel);
void readSensors();
void timerInit();
void waitUs(unsigned int us);
void waitMs(unsigned int ms);
void LCDnibble(uint8_t value);
void LCDcommand(uint8_t command);
void LCDdata(uint8_t value);
void LCDinit();
void LCDline(uint8_t row, const char *str);
void updateLCD();
void U0init();
void U0putchar(char c);
void U0print(const char *str);
void logEvent(const char *msg);
void logPlant(const char *event, uint8_t plant);
void logReadings();
void serviceSerial();
void TWIinit();
bool TWIwait();
bool TWIstart();
bool TWIwrite(uint8_t data, uint8_t expectedStatus);
bool TWIread(uint8_t &data, bool ack);
void TWIstop();
bool RTCreadRegisters(uint8_t reg, uint8_t *data, uint8_t count);
bool RTCwriteRegisters(uint8_t reg, const uint8_t *data, uint8_t count);
uint8_t fromBCD(uint8_t value);
uint8_t toBCD(uint8_t value);
void checkPumpSafety();
bool offButtonConfirmed();

// ---------------- Main program ----------------
void setup() {
    // Set relay output latches HIGH before enabling outputs.
    PORTA |= RELAYS;
    DDRA |= RELAYS;

    // OFF D25, RESET D26, MANUAL D27: inputs with pull-ups.
    DDRA &= ~0x38;
    PORTA |= 0x38;

    // ON D2 = PE4 / INT4.
    DDRE &= ~0x10;
    PORTE |= 0x10;

    // State LEDs: D28/D29 = PA6/PA7; D30/D31 = PC7/PC6.
    PORTA &= ~0xC0;
    PORTC &= ~0xC0;
    DDRA |= 0xC0;
    DDRC |= 0xC0;

    U0init();
    ADCinit();
    timerInit();
    LCDinit();
    TWIinit();
    updateLEDs();
    updateLCD();

    attachInterrupt(digitalPinToInterrupt(2), onStartISR, FALLING);
    logEvent("System started: OFF");
    U0print("RTC setup if needed: T YYYY-MM-DD HH:MM:SS\r\n");
}

void loop() {
    unsigned long now = millis();

    bool reset = buttonPressed(resetButton, now);
    bool manual = buttonPressed(manualButton, now);

    // Atomically consume the flag set by the ON interrupt.
    uint8_t saved = SREG;
    cli();
    bool edge = startIRQ;
    startIRQ = false;
    SREG = saved;

    // OFF has highest priority after a 25 ms stable LOW.
    bool offConfirmed = offButtonConfirmed();
    if (offRequested || offConfirmed) {
        offRequested = false;
        startPending = false;
        if (state != OFF) {
            changeState(OFF);
            logEvent("OFF button D25 confirmed");
        }
    } else {
        if (reset) {
            stopPump();
            manualQueued = -1;
            manualNext = autoNext = 0;
            cooling[0] = cooling[1] = false;
            startPending = false;
            changeState(IDLE);
            logEvent("RESET pressed");
        } else if (state == OFF) {
            if (edge) {
                startPending = true;
                startEdge = now;
            }
            if (startPending && now - startEdge >= DEBOUNCE_MS) {
                startPending = false;
                if (!(PINE & 0x10)) {
                    changeState(IDLE);
                    logEvent("ON button D2 confirmed");
                }
            }
        } else {
            startPending = false;
        }

        // One queued manual request; alternate plant selection on each request.
        if (!reset && manual && (state == IDLE || state == ACTIVE) && manualQueued < 0) {
            manualQueued = manualNext;
            manualNext ^= 1;
            refreshDisplay = true;
            logPlant("Manual request", manualQueued);
        }
    }

    // End a watering cycle without a blocking delay.
    if (state == ACTIVE && millis() - pumpStarted >= WATER_MS)
        changeState(IDLE);

    // Sample once per second in every non-OFF state.
    now = millis();
    if (state != OFF && (!sampled || now - lastSample >= SAMPLE_MS)) {
        lastSample = now;
        readSensors();
        sampled = true;
        if ((!valid[0] || !valid[1]) && state != ERROR) {
            changeState(ERROR);
            logEvent("Sensor fault: check A0/A15 and sensor power");
        }
    }

    // Leave both relays OFF for two seconds between watering cycles.
    if (pumpGap && millis() - lastPumpStop >= PUMP_GAP_MS) pumpGap = false;

    // Choose a plant only when idle, and never energize both relays.
    if (state == IDLE && !pumpGap && sampled && valid[0] && valid[1] && !offRequested && (PINA & 0x08)) {
        if (manualQueued >= 0) {
            uint8_t plant = manualQueued;
            manualQueued = -1;
            startPump(plant);
        } else {
            now = millis();
            for (uint8_t i = 0; i < 2; i++) {
                uint8_t plant = (autoNext + i) % 2;
                if (cooling[plant] && now - lastWatered[plant] >= SOAK_MS)
                    cooling[plant] = false;
                if (!cooling[plant] && moisture[plant] < MOISTURE_LIMIT) {
                    autoNext = (plant + 1) % 2;
                    startPump(plant);
                    break;
                }
            }
        }
    }

    // Display immediately on state changes and report readings every minute.
    now = millis();
    if (state != OFF && (reportNow || now - lastReport >= REPORT_MS)) {
        lastReport = now;
        reportNow = false;
        refreshDisplay = true;
        logReadings();
    }
    if (refreshDisplay) updateLCD();

    // Optional serial command to set the RTC; no Arduino Serial library.
    serviceSerial();
}

// ---------------- Buttons and state control ----------------
void onStartISR() {
    startIRQ = true;
}

bool buttonPressed(Button &button, unsigned long now) {
    bool pressed = !(PINA & button.mask);
    if (pressed != button.rawPressed) {
        button.rawPressed = pressed;
        button.changed = now;
    }
    if (pressed != button.stablePressed && now - button.changed >= DEBOUNCE_MS) {
        button.stablePressed = pressed;
        return pressed;
    }
    return false;
}

const char *stateName(State s) {
    switch (s) {
        case OFF: return "OFF";
        case IDLE: return "IDLE";
        case ACTIVE: return "ACTIVE";
        case ERROR: return "ERROR";
    }
    return "UNKNOWN";
}

void changeState(State next) {
    if (next != ACTIVE) stopPump();
    state = next;
    if (next == OFF || next == ERROR) manualQueued = -1;
    if (next == OFF) {
        sampled = false;
        reportNow = false;
    }
    if (next == IDLE) sampled = false; // Fresh reading before next cycle.
    if (next != OFF) reportNow = true;
    updateLEDs();
    refreshDisplay = true;
    char msg[30];
    snprintf(msg, sizeof(msg), "State: %s", stateName(state));
    logEvent(msg);
}

void updateLEDs() {
    PORTA &= ~0xC0;
    PORTC &= ~0xC0;
    switch (state) {
        case OFF:    PORTC |= 0x80; break; // Red
        case IDLE:   PORTA |= 0x40; break; // Green
        case ACTIVE: PORTC |= 0x40; break; // Blue
        case ERROR:  PORTA |= 0x80; break; // Yellow
    }
}

void startPump(uint8_t plant) {
    PORTA |= RELAYS;
    if (offRequested || !(PINA & 0x08)) return; // Recheck OFF before energizing.
    runningPlant = plant;
    pumpStarted = millis();
    PORTA &= ~(1 << plant);
    changeState(ACTIVE);
    logPlant("Pump ON", plant);
}

// Also check OFF during short peripheral waits, so logging cannot hold a pump on.
bool offButtonConfirmed() {
    if (PINA & 0x08) {
        offLow = false;
        return false;
    }
    if (!offLow) {
        offLow = true;
        offLowSince = millis();
    }
    return millis() - offLowSince >= DEBOUNCE_MS;
}

void checkPumpSafety() {
    bool confirmed = offButtonConfirmed();
    if (runningPlant >= 0) {
        if (confirmed) {
            PORTA |= RELAYS;
            offRequested = true;
        }
        if (millis() - pumpStarted >= WATER_MS) PORTA |= RELAYS;
    }
}

void stopPump() {
    PORTA |= RELAYS; // Stop hardware before logging.
    if (runningPlant >= 0) {
        uint8_t plant = runningPlant;
        runningPlant = -1;
        lastWatered[plant] = millis();
        lastPumpStop = lastWatered[plant];
        pumpGap = true;
        cooling[plant] = true;
        logPlant("Pump OFF", plant);
    }
}

// ---------------- ADC ----------------
void ADCinit() {
    DDRF &= ~0x01; PORTF &= ~0x01; // A0 / PF0
    DDRK &= ~0x80; PORTK &= ~0x80; // A15 / PK7
    DIDR0 |= 0x01;
    DIDR2 |= 0x80;
    ADMUX = 0x40;  // AVCC reference, right-adjusted
    ADCSRB = 0x00;
    ADCSRA = 0x87; // ADC enabled, prescaler 128
}

unsigned int ADCread(uint8_t channel) {
    if (channel >= 8) ADCSRB |= 0x08;
    else ADCSRB &= ~0x08;
    ADMUX = 0x40 | (channel & 0x07);
    // Discard first result after changing multiplexer channels.
    ADCSRA |= 0x40;
    while (ADCSRA & 0x40);
    (void)ADC;
    ADCSRA |= 0x40;
    while (ADCSRA & 0x40);
    return ADC;
}

void readSensors() {
    raw[0] = ADCread(0);
    raw[1] = ADCread(15);
    for (uint8_t i = 0; i < 2; i++) {
        valid[i] = raw[i] >= ADC_MIN_VALID && raw[i] <= ADC_MAX_VALID && WET[i] != DRY[i];
        if (valid[i]) {
            long p = ((long)raw[i] - DRY[i]) * 100L / (WET[i] - DRY[i]);
            if (p < 0) p = 0;
            if (p > 100) p = 100;
            moisture[i] = (int)p;
        } else moisture[i] = -1;
    }
}

// ---------------- LCD / Timer1 ----------------
void timerInit() {
    TCCR1A = 0;
    TCCR1B = 0;
    TIMSK1 = 0;
}

void waitUs(unsigned int us) {
    TCCR1B = 0;
    TCNT1 = 0;
    OCR1A = (unsigned long)us * 2 - 1; // 16 MHz / 8 = 2 MHz
    TIFR1 = 0x02;
    TCCR1B = 0x0A; // CTC, prescaler 8
    while (!(TIFR1 & 0x02)) checkPumpSafety();
    TCCR1B = 0;
}

void waitMs(unsigned int ms) {
    while (ms--) waitUs(1000);
}

void LCDnibble(uint8_t value) {
    PORTC &= ~0x3D; // Preserve RS and both state LEDs.
    if (value & 0x01) PORTC |= 0x08; // LCD D4 = PC3
    if (value & 0x02) PORTC |= 0x04; // LCD D5 = PC2
    if (value & 0x04) PORTC |= 0x20; // LCD D6 = PC5
    if (value & 0x08) PORTC |= 0x10; // LCD D7 = PC4
    waitUs(1);
    PORTC |= LCD_E;
    waitUs(1);
    PORTC &= ~LCD_E;
    waitUs(50);
}

void LCDcommand(uint8_t command) {
    PORTC &= ~LCD_RS;
    LCDnibble(command >> 4);
    LCDnibble(command & 0x0F);
    if (command == 0x01 || command == 0x02) waitMs(2);
}

void LCDdata(uint8_t value) {
    PORTC |= LCD_RS;
    LCDnibble(value >> 4);
    LCDnibble(value & 0x0F);
}

void LCDinit() {
    DDRC |= 0x3F;
    PORTC &= ~0x3F;
    waitMs(50);
    LCDnibble(0x03); waitMs(5);
    LCDnibble(0x03); waitMs(1);
    LCDnibble(0x03); waitMs(1);
    LCDnibble(0x02); waitMs(1);
    LCDcommand(0x28);
    LCDcommand(0x08);
    LCDcommand(0x01);
    LCDcommand(0x06);
    LCDcommand(0x0C);
}

void LCDline(uint8_t row, const char *str) {
    LCDcommand(row == 0 ? 0x80 : 0xC0);
    for (uint8_t i = 0; i < 16; i++) {
        if (*str) LCDdata(*str++);
        else LCDdata(' ');
    }
}

void updateLCD() {
    refreshDisplay = false;
    char line[17];
    if (state == OFF) {
        LCDline(0, "SYSTEM OFF");
        LCDline(1, "Press ON");
        return;
    }
    char p1[5], p2[5];
    if (valid[0]) snprintf(p1, sizeof(p1), "%3d%%", moisture[0]);
    else strcpy(p1, " ERR");
    if (valid[1]) snprintf(p2, sizeof(p2), "%3d%%", moisture[1]);
    else strcpy(p2, " ERR");
    snprintf(line, sizeof(line), "P1:%s P2:%s", p1, p2);
    LCDline(0, line);
    if (state == IDLE)
        snprintf(line, sizeof(line), "IDLE Manual:P%d", manualNext + 1);
    else if (state == ACTIVE)
        snprintf(line, sizeof(line), "ACTIVE: Plant %d", runningPlant + 1);
    else strcpy(line, "ERROR: RESET");
    LCDline(1, line);
}

// ---------------- UART0 / logging ----------------
void U0init() {
    UCSR0A = 0;
    UCSR0B = 0x18;
    UCSR0C = 0x06;
    UBRR0 = 103; // 9600 baud at 16 MHz
}

void U0putchar(char c) {
    while (!(UCSR0A & 0x20)) checkPumpSafety();
    UDR0 = c;
}

void U0print(const char *str) {
    while (*str) U0putchar(*str++);
}

void logEvent(const char *msg) {
    DateTime dt;
    char timestamp[25];
    if (RTCread(dt)) {
        snprintf(timestamp, sizeof(timestamp), "%04u-%02d-%02d %02d:%02d:%02d",
                 dt.year, dt.month, dt.day, dt.hour, dt.minute, dt.second);
        U0print(timestamp);
    } else U0print("[RTC unavailable]");
    U0print(" | ");
    U0print(msg);
    U0print("\r\n");
}

void logPlant(const char *event, uint8_t plant) {
    char msg[45];
    snprintf(msg, sizeof(msg), "%s: Plant %d (%d%%)", event, plant + 1, moisture[plant]);
    logEvent(msg);
}

void logReadings() {
    char msg[90];
    snprintf(msg, sizeof(msg), "%s | P1 ADC=%u moisture=%d%% | P2 ADC=%u moisture=%d%%",
             stateName(state), raw[0], moisture[0], raw[1], moisture[1]);
    logEvent(msg);
}

void serviceSerial() {
    static char line[32];
    static uint8_t length = 0;
    static bool overflow = false;
    // Bound the amount of serial input processed per pass.
    for (uint8_t n = 0; n < 16 && (UCSR0A & 0x80); n++) {
        char c = UDR0;
        if (c == '\r' || c == '\n') {
            if (length && !overflow) {
                line[length] = '\0';
                unsigned int y, m, d, h, min, sec;
                char extra;
                if (sscanf(line, "T %u-%u-%u %u:%u:%u%c", &y, &m, &d, &h, &min, &sec, &extra) == 6 &&
                    m <= 12 && d <= 31 && h <= 23 && min <= 59 && sec <= 59) {
                    DateTime dt = {y, (uint8_t)m, (uint8_t)d, (uint8_t)h, (uint8_t)min, (uint8_t)sec};
                    if (validDate(dt) && RTCset(dt)) logEvent("RTC time set");
                    else U0print("Invalid date or RTC communication failed\r\n");
                } else U0print("Use: T YYYY-MM-DD HH:MM:SS\r\n");
            }
            length = 0;
            overflow = false;
        } else if (!overflow) {
            if (length < sizeof(line) - 1) line[length++] = c;
            else overflow = true;
        }
    }
}

// ---------------- I2C / TWI registers ----------------
void TWIinit() {
    DDRD &= ~0x03;
    PORTD |= 0x03; // Internal pull-ups supplement module pull-ups.
    TWSR = 0;
    TWBR = 72; // 100 kHz at 16 MHz, prescaler 1
    TWCR = 0x04;
}

bool TWIwait() {
    unsigned long start = millis();
    while (!(TWCR & 0x80)) {
        checkPumpSafety();
        if (millis() - start >= 25UL) return false;
    }
    return true;
}

bool TWIstart() {
    TWCR = 0xA4; // TWINT, TWSTA, TWEN
    if (!TWIwait()) return false;
    uint8_t status = TWSR & 0xF8;
    return status == 0x08 || status == 0x10;
}

bool TWIwrite(uint8_t data, uint8_t expectedStatus) {
    TWDR = data;
    TWCR = 0x84;
    return TWIwait() && (TWSR & 0xF8) == expectedStatus;
}

bool TWIread(uint8_t &data, bool ack) {
    TWCR = ack ? 0xC4 : 0x84;
    if (!TWIwait() || (TWSR & 0xF8) != (ack ? 0x50 : 0x58)) return false;
    data = TWDR;
    return true;
}

void TWIstop() {
    TWCR = 0x94;
    unsigned long start = millis();
    while (TWCR & 0x10) {
        checkPumpSafety();
        if (millis() - start >= 25UL) {
            TWCR = 0;
            TWIinit();
            break;
        }
    }
}

bool RTCreadRegisters(uint8_t reg, uint8_t *data, uint8_t count) {
    bool ok = TWIstart() && TWIwrite(RTC_ADDRESS << 1, 0x18) &&
              TWIwrite(reg, 0x28) && TWIstart() &&
              TWIwrite((RTC_ADDRESS << 1) | 1, 0x40);
    for (uint8_t i = 0; ok && i < count; i++)
        ok = TWIread(data[i], i + 1 < count);
    TWIstop();
    return ok;
}

bool RTCwriteRegisters(uint8_t reg, const uint8_t *data, uint8_t count) {
    bool ok = TWIstart() && TWIwrite(RTC_ADDRESS << 1, 0x18) && TWIwrite(reg, 0x28);
    for (uint8_t i = 0; ok && i < count; i++) ok = TWIwrite(data[i], 0x28);
    TWIstop();
    return ok;
}

// ---------------- DS1307 real-time clock ----------------
uint8_t fromBCD(uint8_t value) {
    if ((value & 0x0F) > 9 || (value >> 4) > 9) return 255;
    return (value >> 4) * 10 + (value & 0x0F);
}

uint8_t toBCD(uint8_t value) {
    return ((value / 10) << 4) | (value % 10);
}

bool validDate(const DateTime &dt) {
    if (dt.year < 2000 || dt.year > 2099 || dt.month < 1 || dt.month > 12 ||
        dt.day < 1 || dt.hour > 23 || dt.minute > 59 || dt.second > 59) return false;
    const uint8_t days[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    uint8_t maxDay = days[dt.month - 1];
    if (dt.month == 2 && dt.year % 4 == 0) maxDay++;
    return dt.day <= maxDay;
}

bool RTCread(DateTime &dt) {
    uint8_t regs[7];
    if (!RTCreadRegisters(0, regs, sizeof(regs))) return false;
    // DS1307 seconds register bit 7: clock halt (CH).
    if (regs[0] & 0x80) return false;
    dt.second = fromBCD(regs[0] & 0x7F);
    dt.minute = fromBCD(regs[1] & 0x7F);
    if (regs[2] & 0x40) {
        uint8_t h = fromBCD(regs[2] & 0x1F);
        if (h < 1 || h > 12) return false;
        dt.hour = h % 12 + ((regs[2] & 0x20) ? 12 : 0);
    } else dt.hour = fromBCD(regs[2] & 0x3F);
    dt.day = fromBCD(regs[4] & 0x3F);
    dt.month = fromBCD(regs[5] & 0x1F);
    dt.year = 2000 + fromBCD(regs[6]);
    return validDate(dt);
}

bool RTCset(const DateTime &dt) {
    if (!validDate(dt)) return false;
    // Day of week: 1=Sunday, 7=Saturday (not used for logging).
    const uint8_t monthOffset[] = {0,3,2,5,0,3,5,1,4,6,2,4};
    unsigned int y = dt.year - (dt.month < 3 ? 1 : 0);
    uint8_t dow = (y + y/4 - y/100 + y/400 + monthOffset[dt.month-1] + dt.day) % 7 + 1;
    uint8_t regs[7] = {toBCD(dt.second), toBCD(dt.minute), toBCD(dt.hour), dow,
                       toBCD(dt.day), toBCD(dt.month), toBCD(dt.year - 2000)};
    // Writing seconds with CH=0 starts the DS1307 oscillator.
    return RTCwriteRegisters(0, regs, sizeof(regs));
}
