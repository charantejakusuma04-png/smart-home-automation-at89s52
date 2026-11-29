/*
 * Smart Home Automation System using AT89S52
 * Crystal: 11.0592 MHz | Compiler: Keil C51
 *
 * Features: automatic door (HC-SR04 + SG90), automatic light (LDR) and fan (LM35)
 * through ADC0809, Bluetooth control (HC-05, 9600 baud), 16x2 LCD in 4-bit mode.
 * Timer 0: ADC clock on P3.7 | Timer 1: ultrasonic + servo | Timer 2: UART baud rate
 *
 * Bluetooth commands: AUTO, MANUAL, LIGHT ON, LIGHT OFF, FAN ON, FAN OFF, STATUS
 */
#include <reg52.h>
#include <intrins.h>
#include <string.h>

/* ================= PIN DEFINITIONS ================= */
sbit RS  = P1^0;   sbit EN = P1^1;
sbit D4  = P1^4;   sbit D5 = P1^5;   sbit D6 = P1^6;   sbit D7 = P1^7;

sbit LIGHT_RELAY = P1^2;
sbit FAN_RELAY   = P1^3;

sbit ADC_ALE   = P2^0;
sbit ADC_START = P2^1;
sbit ADC_EOC   = P2^2;
sbit ADC_OE    = P2^3;
sbit ADC_A     = P2^4;
sbit ADC_CLK   = P3^7;

sbit TRIG  = P2^5;
sbit ECHO  = P2^6;
sbit SERVO = P2^7;

/* ================= SETTINGS (tune these) ================= */
#define RELAY_ON   0        // active-LOW module: 0 = ON. If yours is active-HIGH, swap these two
#define RELAY_OFF  1

#define SERVO_CLOSED 461    // 0 degrees  (about 0.5 ms)
#define SERVO_OPEN   1382   // 90 degrees (about 1.5 ms)
#define FRAME_COUNTS 18432  // 20 ms at 11.0592 MHz
#define DOOR_CM      10     // open when object is closer than this
#define CLEAR_FRAMES 90     // about 2 s of "clear" before closing

#define LDR_DARK     80     // below this  -> light ON  (auto mode)
#define LDR_BRIGHT   120    // above this  -> light OFF (auto mode)
#define FAN_ON_TEMP  30     // deg C and above -> fan ON
#define FAN_OFF_TEMP 28     // deg C and below -> fan OFF

#define LCD_REFRESH  4      // re-initialise LCD every 4 screen updates (about 1 s)

/* ================= GLOBAL STATE ================= */
bit auto_mode  = 1;
bit light_on   = 0;
bit fan_on     = 0;
bit door_open  = 0;
bit tx_busy    = 0;
bit last_light = 0;
bit last_fan   = 0;

unsigned int  temp = 0;
unsigned char ldr_val = 0, last_adc[2] = {0, 0};

volatile unsigned char rx_buf[16];
volatile unsigned char rx_idx = 0, rx_idle = 0, rx_done = 0;

/* ================= DELAYS ================= */
void delay_ms(unsigned int ms) {
    unsigned int i, j;
    for (i = 0; i < ms; i++)
        for (j = 0; j < 123; j++);
}
void lcd_wait(void) {                 // roughly 50 us
    unsigned char i;
    for (i = 0; i < 25; i++);
}

/* ================= TIMER 0 : ADC CLOCK ON P3.7 ================= */
void timer0_isr(void) interrupt 1 {
    ADC_CLK = !ADC_CLK;
}
void adc_clock_start(void) {
    TH0 = 226; TL0 = 226;             // Mode 2 auto-reload, toggles about every 33 us
    ET0 = 1;
    TR0 = 1;
}

/* ================= UART (HC-05) : Timer 2 baud generator ================= */
void serial_isr(void) interrupt 4 {
    if (RI) {
        unsigned char c;
        RI = 0;
        c = SBUF;
        rx_idle = 0;
        if (c == '\r' || c == '\n') {
            if (rx_idx > 0) rx_done = 1;
        } else if (!rx_done && rx_idx < 15) {
            if (c >= 'a' && c <= 'z') c -= 32;     // make uppercase
            rx_buf[rx_idx++] = c;
        }
    }
    if (TI) {
        TI = 0;
        tx_busy = 0;
    }
}
void uart_init(void) {
    SCON   = 0x50;       // mode 1, 8-bit UART, receive enabled
    RCAP2H = 0xFF;       // 9600 baud from Timer 2
    RCAP2L = 0xDC;
    T2CON  = 0x34;       // Timer 2 as baud generator for RX and TX, run
    ES = 1;
    EA = 1;
}
void uart_putc(char c) {
    while (tx_busy);
    tx_busy = 1;
    SBUF = c;
}
void uart_puts(char *s) { while (*s) uart_putc(*s++); }
void uart_num(unsigned int n) {
    if (n >= 100) uart_putc('0' + (n / 100) % 10);
    if (n >= 10)  uart_putc('0' + (n / 10) % 10);
    uart_putc('0' + n % 10);
}

/* ================= LCD (4-bit, pin by pin) ================= */
void lcd_send_nibble(unsigned char n) {
    D4 = n & 1;
    D5 = (n >> 1) & 1;
    D6 = (n >> 2) & 1;
    D7 = (n >> 3) & 1;
    _nop_(); _nop_();
    EN = 1;
    _nop_(); _nop_(); _nop_(); _nop_(); _nop_(); _nop_(); _nop_(); _nop_();
    EN = 0;
    lcd_wait();
}
void lcd_cmd(unsigned char c) {
    RS = 0;
    lcd_send_nibble(c >> 4);
    lcd_send_nibble(c & 0x0F);
}
void lcd_data(unsigned char d) {
    RS = 1;
    lcd_send_nibble(d >> 4);
    lcd_send_nibble(d & 0x0F);
}

/* Re-sync the LCD (also fixes a garbled display). Does not clear the screen. */
void lcd_reinit(void) {
    RS = 0;
    lcd_send_nibble(0x03); delay_ms(5);
    lcd_send_nibble(0x03); delay_ms(1);
    lcd_send_nibble(0x03); delay_ms(1);
    lcd_send_nibble(0x02); delay_ms(1);   // switch to 4-bit mode
    lcd_cmd(0x28);                        // 4-bit, 2 lines
    lcd_cmd(0x0C);                        // display ON, cursor OFF
    lcd_cmd(0x06);                        // cursor moves right
    lcd_cmd(0x02); delay_ms(2);           // return home, cancels any shift
}
void lcd_init(void) {
    delay_ms(20);
    lcd_reinit();
    lcd_cmd(0x01); delay_ms(3);           // clear once at start
}
void lcd_print(char *s) { while (*s) lcd_data(*s++); }
void lcd_num2(unsigned int n) {
    if (n > 99) n = 99;
    lcd_data('0' + n / 10);
    lcd_data('0' + n % 10);
}
void lcd_onoff(bit on) { lcd_print(on ? "ON " : "OFF"); }

/* ================= ADC0809 ================= */
unsigned char adc_read(unsigned char ch) {
    unsigned int t;
    unsigned char v;

    ADC_A = ch ? 1 : 0;
    ADC_ALE = 0; ADC_START = 0;
    ADC_ALE = 1; ADC_START = 1;
    _nop_(); _nop_(); _nop_(); _nop_();
    ADC_ALE = 0; ADC_START = 0;

    t = 2000; while (ADC_EOC && --t);       // EOC goes low when conversion starts
    t = 5000; while (!ADC_EOC && --t);      // EOC goes high when finished
    if (t == 0) return last_adc[ch];        // timeout: keep the old value

    P0 = 0xFF;                              // P0 as input
    ADC_OE = 1;
    _nop_(); _nop_();
    v = P0;
    ADC_OE = 0;
    last_adc[ch] = v;
    return v;
}

/* ================= SERVO (Timer 1) ================= */
void timer1_wait(unsigned int counts) {
    unsigned int v = 65536UL - counts;
    TH1 = v >> 8;
    TL1 = v & 0xFF;
    TF1 = 0;
    TR1 = 1;
    while (!TF1);
    TR1 = 0;
    TF1 = 0;
}
void servo_frame(unsigned int pulse) {
    SERVO = 1;
    timer1_wait(pulse);
    SERVO = 0;
    timer1_wait(FRAME_COUNTS - pulse);
}

/* ================= ULTRASONIC (Timer 1) ================= */
unsigned int get_distance(void) {
    unsigned int t = 3000, counts;

    TR1 = 0; TF1 = 0; TH1 = 0; TL1 = 0;
    TRIG = 1;
    _nop_(); _nop_(); _nop_(); _nop_(); _nop_();
    _nop_(); _nop_(); _nop_(); _nop_(); _nop_();
    TRIG = 0;

    while (!ECHO && --t);
    if (t == 0) return 999;

    TR1 = 1;
    while (ECHO && TH1 < 0x60);             // stop at about 4.5 m
    TR1 = 0;
    if (ECHO) return 999;

    counts = ((unsigned int)TH1 << 8) | TL1;
    return counts / 54;                     // cm at 11.0592 MHz
}

/* ================= OUTPUTS, DISPLAY, COMMANDS ================= */
void apply_outputs(void) {
    LIGHT_RELAY = light_on ? RELAY_ON : RELAY_OFF;
    FAN_RELAY   = fan_on   ? RELAY_ON : RELAY_OFF;

    if (light_on != last_light || fan_on != last_fan) {
        last_light = light_on;
        last_fan   = fan_on;
        delay_ms(30);                       // let the relay spike settle
    }
}

void update_lcd(void) {
    static unsigned char refresh = 0;

    if (++refresh >= LCD_REFRESH) {         // periodic re-sync = self-healing display
        refresh = 0;
        lcd_reinit();
    }

    lcd_cmd(0x80);
    lcd_print("T:"); lcd_num2(temp); lcd_print("C Fan:"); lcd_onoff(fan_on);
    lcd_print(" "); lcd_data(auto_mode ? 'A' : 'M'); lcd_print(" ");
    lcd_cmd(0xC0);
    lcd_print("Lt:"); lcd_onoff(light_on);
    lcd_print(" Dr:"); lcd_print(door_open ? "OPEN" : "CLSD");
    lcd_print("  ");
}

void send_status(void) {
    uart_puts("TEMP="); uart_num(temp);
    uart_puts("C LDR="); uart_num(ldr_val);
    uart_puts(" LIGHT="); uart_puts(light_on ? "ON" : "OFF");
    uart_puts(" FAN=");   uart_puts(fan_on ? "ON" : "OFF");
    uart_puts(" DOOR=");  uart_puts(door_open ? "OPEN" : "CLOSED");
    uart_puts(" MODE=");  uart_puts(auto_mode ? "AUTO" : "MANUAL");
    uart_puts("\r\n");
}

void process_command(void) {
    unsigned char cmd[16], i;

    ES = 0;                                  // copy the command safely
    for (i = 0; i < rx_idx; i++) cmd[i] = rx_buf[i];
    cmd[rx_idx] = 0;
    rx_idx = 0; rx_done = 0; rx_idle = 0;
    ES = 1;

    if (!strcmp(cmd, "AUTO")) {
        auto_mode = 1; uart_puts("MODE AUTO\r\n");
    } else if (!strcmp(cmd, "MANUAL")) {
        auto_mode = 0; uart_puts("MODE MANUAL\r\n");
    } else if (!strcmp(cmd, "STATUS")) {
        send_status();
    } else if (!strcmp(cmd, "LIGHT ON") || !strcmp(cmd, "LIGHT OFF") ||
               !strcmp(cmd, "FAN ON")   || !strcmp(cmd, "FAN OFF")) {
        if (auto_mode) {
            uart_puts("SEND MANUAL FIRST\r\n");
        } else {
            if      (!strcmp(cmd, "LIGHT ON"))  light_on = 1;
            else if (!strcmp(cmd, "LIGHT OFF")) light_on = 0;
            else if (!strcmp(cmd, "FAN ON"))    fan_on = 1;
            else                                fan_on = 0;
            uart_puts("OK\r\n");
        }
    } else {
        uart_puts("UNKNOWN\r\n");
    }
    apply_outputs();
    update_lcd();
}

/* ================= MAIN ================= */
void main() {
    unsigned int dist;
    unsigned char clear_count = 0, slow_tick = 10;

    LIGHT_RELAY = RELAY_OFF;                 // relays off first
    FAN_RELAY   = RELAY_OFF;
    ADC_ALE = 0; ADC_START = 0; ADC_OE = 0; ADC_EOC = 1; ADC_A = 0;
    ECHO = 1; TRIG = 0; SERVO = 0;

    TMOD = 0x12;                             // Timer 0: mode 2, Timer 1: mode 1
    adc_clock_start();
    uart_init();
    lcd_init();

    lcd_cmd(0x80); lcd_print("Smart Home Auto");
    lcd_cmd(0xC0); lcd_print("AT89S52 Ready");
    delay_ms(1000);
    lcd_cmd(0x01); delay_ms(3);

    while (1) {
        /* ---- automatic door (works in both modes) ---- */
        dist = get_distance();
        if (dist < DOOR_CM) {
            clear_count = 0;
            door_open = 1;
        } else if (door_open) {
            if (++clear_count >= CLEAR_FRAMES) door_open = 0;
        }
        servo_frame(door_open ? SERVO_OPEN : SERVO_CLOSED);

        /* ---- Bluetooth command (ends with newline, or 4 frames of silence) ---- */
        if (rx_idx > 0 && !rx_done) {
            if (++rx_idle >= 4) rx_done = 1;
        }
        if (rx_done) process_command();

        /* ---- sensors, automation and display about every 0.25 s ---- */
        if (++slow_tick >= 10) {
            slow_tick = 0;
            ldr_val = adc_read(0);                                    // LDR on IN0
            temp = (unsigned int)(((unsigned long)adc_read(1) * 500UL) / 256UL);  // LM35 on IN1

            if (auto_mode) {
                if (ldr_val < LDR_DARK)        light_on = 1;
                else if (ldr_val > LDR_BRIGHT) light_on = 0;
                if (temp >= FAN_ON_TEMP)       fan_on = 1;
                else if (temp <= FAN_OFF_TEMP) fan_on = 0;
            }
            apply_outputs();
            update_lcd();
        }
    }
}
