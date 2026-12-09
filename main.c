#include <xc.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#pragma config FOSC = INTRC_NOCLKOUT
#pragma config WDTE = OFF
#pragma config PWRTE = ON
#pragma config MCLRE = ON
#pragma config CP = OFF
#pragma config CPD = OFF
#pragma config BOREN = OFF
#pragma config IESO = OFF
#pragma config FCMEN = OFF
#pragma config LVP = OFF
#pragma config BOR4V = BOR40V
#pragma config WRT = OFF

#define _XTAL_FREQ 8000000UL
#define BME_ADDR 0x76u
#define MPU_ADDR 0x68u
#define SERVO_TICKS_MIN 2000u   /* 1.0 ms at 0.5 us/tick */
#define SERVO_TICKS_MAX 4000u   /* 2.0 ms at 0.5 us/tick */
#define SERVO_FRAME_TICKS 40000u /* 20 ms at 0.5 us/tick */

typedef struct {
    uint16_t t1;
    int16_t t2;
    int16_t t3;
    uint16_t p1;
    int16_t p2;
    int16_t p3;
    int16_t p4;
    int16_t p5;
    int16_t p6;
    int16_t p7;
    int16_t p8;
    int16_t p9;
} BME_Calibration;

static BME_Calibration bmeCal;
static volatile uint32_t systemMs = 0;
static volatile uint16_t servoPulseTicks = 3000u;
static volatile uint8_t servoHighPhase = 0u;
static uint8_t bmeReady = 0u;
static uint8_t mpuReady = 0u;
static char commandBuffer[12];
static uint8_t commandIndex = 0u;
static uint8_t buzzerActive = 0u;
static uint32_t buzzerDeadline = 0u;

static uint8_t I2C_WaitFlag(void)
{
    uint16_t timeout = 60000u;
    while (!PIR1bits.SSPIF && timeout > 0u) {
        timeout--;
    }
    PIR1bits.SSPIF = 0;
    return (timeout > 0u) ? 1u : 0u;
}

static uint8_t I2C_WaitIdle(void)
{
    uint16_t timeout = 60000u;
    while (((SSPCON2 & 0x1Fu) != 0u || SSPSTATbits.R_W != 0u) && timeout > 0u) {
        timeout--;
    }
    return (timeout > 0u) ? 1u : 0u;
}

static void I2C_Init(void)
{
    TRISCbits.TRISC3 = 1;
    TRISCbits.TRISC4 = 1;
    SSPSTAT = 0x80;
    SSPCON = 0x28;
    SSPCON2 = 0x00;
    SSPADD = 19u; /* 100 kHz with Fosc = 8 MHz */
    PIR1bits.SSPIF = 0;
}

static uint8_t I2C_Start(void)
{
    if (!I2C_WaitIdle()) return 0u;
    PIR1bits.SSPIF = 0;
    SSPCON2bits.SEN = 1;
    return I2C_WaitFlag();
}

static uint8_t I2C_Restart(void)
{
    if (!I2C_WaitIdle()) return 0u;
    PIR1bits.SSPIF = 0;
    SSPCON2bits.RSEN = 1;
    return I2C_WaitFlag();
}

static uint8_t I2C_Stop(void)
{
    if (!I2C_WaitIdle()) return 0u;
    PIR1bits.SSPIF = 0;
    SSPCON2bits.PEN = 1;
    return I2C_WaitFlag();
}

static uint8_t I2C_WriteByte(uint8_t value)
{
    if (!I2C_WaitIdle()) return 0u;
    PIR1bits.SSPIF = 0;
    SSPBUF = value;
    if (!I2C_WaitFlag()) return 0u;
    return (SSPCON2bits.ACKSTAT == 0u) ? 1u : 0u;
}

static uint8_t I2C_ReadByte(uint8_t sendAck, uint8_t *value)
{
    if (!I2C_WaitIdle()) return 0u;
    PIR1bits.SSPIF = 0;
    SSPCON2bits.RCEN = 1;
    if (!I2C_WaitFlag()) return 0u;
    *value = SSPBUF;
    if (!I2C_WaitIdle()) return 0u;
    PIR1bits.SSPIF = 0;
    SSPCON2bits.ACKDT = sendAck ? 0u : 1u;
    SSPCON2bits.ACKEN = 1;
    return I2C_WaitFlag();
}

static uint8_t I2C_WriteReg(uint8_t address7, uint8_t reg, uint8_t value)
{
    uint8_t ok = 0u;
    if (!I2C_Start()) goto done;
    if (!I2C_WriteByte((uint8_t)(address7 << 1))) goto done;
    if (!I2C_WriteByte(reg)) goto done;
    if (!I2C_WriteByte(value)) goto done;
    ok = 1u;
done:
    I2C_Stop();
    return ok;
}

static uint8_t I2C_ReadReg(uint8_t address7, uint8_t reg, uint8_t *value)
{
    uint8_t ok = 0u;
    if (!I2C_Start()) goto done;
    if (!I2C_WriteByte((uint8_t)(address7 << 1))) goto done;
    if (!I2C_WriteByte(reg)) goto done;
    if (!I2C_Restart()) goto done;
    if (!I2C_WriteByte((uint8_t)((address7 << 1) | 1u))) goto done;
    if (!I2C_ReadByte(0u, value)) goto done;
    ok = 1u;
done:
    I2C_Stop();
    return ok;
}

static uint8_t I2C_ReadBlock(uint8_t address7, uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t i;
    uint8_t ok = 0u;
    if (length == 0u) return 0u;
    if (!I2C_Start()) goto done;
    if (!I2C_WriteByte((uint8_t)(address7 << 1))) goto done;
    if (!I2C_WriteByte(reg)) goto done;
    if (!I2C_Restart()) goto done;
    if (!I2C_WriteByte((uint8_t)((address7 << 1) | 1u))) goto done;
    for (i = 0u; i < length; i++) {
        if (!I2C_ReadByte((i < (uint8_t)(length - 1u)) ? 1u : 0u, &data[i])) goto done;
    }
    ok = 1u;
done:
    I2C_Stop();
    return ok;
}

static uint16_t ReadU16LE(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[1] << 8) | p[0];
}

static int16_t ReadS16LE(const uint8_t *p)
{
    return (int16_t)ReadU16LE(p);
}

static uint8_t BME280_Init(void)
{
    uint8_t id = 0u;
    uint8_t c[24];
    if (!I2C_ReadReg(BME_ADDR, 0xD0u, &id) || id != 0x60u) return 0u;
    if (!I2C_WriteReg(BME_ADDR, 0xE0u, 0xB6u)) return 0u;
    __delay_ms(10);
    if (!I2C_WriteReg(BME_ADDR, 0xF2u, 0x00u)) return 0u;
    if (!I2C_WriteReg(BME_ADDR, 0xF5u, 0x00u)) return 0u;
    if (!I2C_WriteReg(BME_ADDR, 0xF4u, 0x27u)) return 0u;
    __delay_ms(10);
    if (!I2C_ReadBlock(BME_ADDR, 0x88u, c, 24u)) return 0u;

    bmeCal.t1 = ReadU16LE(&c[0]);
    bmeCal.t2 = ReadS16LE(&c[2]);
    bmeCal.t3 = ReadS16LE(&c[4]);
    bmeCal.p1 = ReadU16LE(&c[6]);
    bmeCal.p2 = ReadS16LE(&c[8]);
    bmeCal.p3 = ReadS16LE(&c[10]);
    bmeCal.p4 = ReadS16LE(&c[12]);
    bmeCal.p5 = ReadS16LE(&c[14]);
    bmeCal.p6 = ReadS16LE(&c[16]);
    bmeCal.p7 = ReadS16LE(&c[18]);
    bmeCal.p8 = ReadS16LE(&c[20]);
    bmeCal.p9 = ReadS16LE(&c[22]);
    return 1u;
}

static uint8_t BME280_ReadRaw(uint32_t *pressureRaw, uint32_t *temperatureRaw)
{
    uint8_t d[6];
    if (!I2C_ReadBlock(BME_ADDR, 0xF7u, d, 6u)) return 0u;
    *pressureRaw = ((uint32_t)d[0] << 12) | ((uint32_t)d[1] << 4) | ((uint32_t)d[2] >> 4);
    *temperatureRaw = ((uint32_t)d[3] << 12) | ((uint32_t)d[4] << 4) | ((uint32_t)d[5] >> 4);
    return 1u;
}

static uint8_t MPU6050_Init(void)
{
    uint8_t id = 0u;
    if (!I2C_ReadReg(MPU_ADDR, 0x75u, &id) || id != 0x68u) return 0u;
    if (!I2C_WriteReg(MPU_ADDR, 0x6Bu, 0x01u)) return 0u;
    __delay_ms(50);
    if (!I2C_WriteReg(MPU_ADDR, 0x19u, 0x09u)) return 0u; /* 100 Hz */
    if (!I2C_WriteReg(MPU_ADDR, 0x1Au, 0x03u)) return 0u; /* DLPF */
    if (!I2C_WriteReg(MPU_ADDR, 0x1Bu, 0x00u)) return 0u; /* +/-250 dps */
    if (!I2C_WriteReg(MPU_ADDR, 0x1Cu, 0x00u)) return 0u; /* +/-2 g */
    return 1u;
}

static int16_t ReadS16BE(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static uint8_t MPU6050_ReadRaw(int16_t *ax, int16_t *ay, int16_t *az,
                               int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t d[14];
    if (!I2C_ReadBlock(MPU_ADDR, 0x3Bu, d, 14u)) return 0u;
    *ax = ReadS16BE(&d[0]);
    *ay = ReadS16BE(&d[2]);
    *az = ReadS16BE(&d[4]);
    *gx = ReadS16BE(&d[8]);
    *gy = ReadS16BE(&d[10]);
    *gz = ReadS16BE(&d[12]);
    return 1u;
}

static uint16_t ADC_Read_KY024(void)
{
    ADCON0 = 0x85u; /* Fosc/32, channel AN1, ADC enabled */
    __delay_us(25);
    ADCON0bits.GO_nDONE = 1;
    while (ADCON0bits.GO_nDONE) { }
    return (uint16_t)(((uint16_t)ADRESH << 8) | ADRESL);
}

static void UART_Init(void)
{
    TRISCbits.TRISC6 = 0;
    TRISCbits.TRISC7 = 1;
    BAUDCTL = 0x00u;
    SPBRGH = 0x00u;
    SPBRG = 51u; /* 9600 baud, BRGH=1, Fosc=8 MHz */
    TXSTA = 0x24u;
    RCSTA = 0x90u; /* serial port enabled, continuous receive */
}

static void UART_WriteChar(char c)
{
    while (!PIR1bits.TXIF) { }
    TXREG = c;
}

static void UART_WriteText(const char *s)
{
    while (*s != '\0') UART_WriteChar(*s++);
}

static void UART_PrintUInt32(uint32_t value)
{
    char digits[10];
    uint8_t n = 0u;
    if (value == 0u) {
        UART_WriteChar('0');
        return;
    }
    while (value > 0u && n < sizeof(digits)) {
        digits[n++] = (char)('0' + (value % 10u));
        value /= 10u;
    }
    while (n > 0u) UART_WriteChar(digits[--n]);
}

static void UART_PrintInt16(int16_t value)
{
    if (value < 0) {
        UART_WriteChar('-');
        UART_PrintUInt32((uint32_t)(-(int32_t)value));
    } else {
        UART_PrintUInt32((uint32_t)value);
    }
}

static void UART_SendCalibration(void)
{
    UART_WriteText("CAL=");
    UART_PrintUInt32(bmeCal.t1); UART_WriteChar(',');
    UART_PrintInt16(bmeCal.t2); UART_WriteChar(',');
    UART_PrintInt16(bmeCal.t3); UART_WriteChar(',');
    UART_PrintUInt32(bmeCal.p1); UART_WriteChar(',');
    UART_PrintInt16(bmeCal.p2); UART_WriteChar(',');
    UART_PrintInt16(bmeCal.p3); UART_WriteChar(',');
    UART_PrintInt16(bmeCal.p4); UART_WriteChar(',');
    UART_PrintInt16(bmeCal.p5); UART_WriteChar(',');
    UART_PrintInt16(bmeCal.p6); UART_WriteChar(',');
    UART_PrintInt16(bmeCal.p7); UART_WriteChar(',');
    UART_PrintInt16(bmeCal.p8); UART_WriteChar(',');
    UART_PrintInt16(bmeCal.p9);
    UART_WriteText("\r\n");
}

static void UART_SendRaw(uint32_t pressureRaw, uint32_t temperatureRaw,
                         uint16_t hall, int16_t ax, int16_t ay, int16_t az,
                         int16_t gx, int16_t gy, int16_t gz,
                         uint8_t bmeSampleOk, uint8_t mpuSampleOk)
{
    UART_WriteText("RAW=");
    UART_PrintUInt32(pressureRaw); UART_WriteChar(',');
    UART_PrintUInt32(temperatureRaw); UART_WriteChar(',');
    UART_PrintUInt32(hall); UART_WriteChar(',');
    UART_PrintInt16(ax); UART_WriteChar(',');
    UART_PrintInt16(ay); UART_WriteChar(',');
    UART_PrintInt16(az); UART_WriteChar(',');
    UART_PrintInt16(gx); UART_WriteChar(',');
    UART_PrintInt16(gy); UART_WriteChar(',');
    UART_PrintInt16(gz); UART_WriteChar(',');
    UART_PrintUInt32(bmeSampleOk); UART_WriteChar(',');
    UART_PrintUInt32(mpuSampleOk);
    UART_WriteText("\r\n");
}

static uint32_t GetSystemMs(void)
{
    uint32_t value;
    INTCONbits.GIE = 0;
    value = systemMs;
    INTCONbits.GIE = 1;
    return value;
}

static void Buzzer_Beep(uint16_t durationMs)
{
    PORTDbits.RD1 = 1;
    buzzerActive = 1u;
    buzzerDeadline = GetSystemMs() + durationMs;
}

static void Buzzer_Update(void)
{
    if (buzzerActive && (int32_t)(GetSystemMs() - buzzerDeadline) >= 0) {
        PORTDbits.RD1 = 0;
        buzzerActive = 0u;
    }
}

static void Servo_SetPulse(uint16_t ticks)
{
    if (ticks < SERVO_TICKS_MIN) ticks = SERVO_TICKS_MIN;
    if (ticks > SERVO_TICKS_MAX) ticks = SERVO_TICKS_MAX;
    INTCONbits.GIE = 0;
    servoPulseTicks = ticks;
    INTCONbits.GIE = 1;
}

static void ProcessCommand(const char *command)
{
    if (strcmp(command, "OPEN") == 0) {
        Servo_SetPulse(SERVO_TICKS_MAX);
        PORTDbits.RD2 = 1;
        PORTDbits.RD3 = 1;
        Buzzer_Beep(70u);
    } else if (strcmp(command, "CLOSE") == 0) {
        Servo_SetPulse(SERVO_TICKS_MIN);
        PORTDbits.RD2 = 0;
        PORTDbits.RD3 = 0;
        Buzzer_Beep(70u);
    } else if (strcmp(command, "CAL?") == 0 && bmeReady) {
        UART_SendCalibration();
    }
}

static void UART_ProcessCommands(void)
{
    while (PIR1bits.RCIF) {
        char c;
        if (RCSTAbits.OERR) {
            RCSTAbits.CREN = 0;
            RCSTAbits.CREN = 1;
        }
        c = RCREG;
        if (c == '\r') continue;
        if (c == '\n') {
            commandBuffer[commandIndex] = '\0';
            ProcessCommand(commandBuffer);
            commandIndex = 0u;
        } else if (commandIndex < (sizeof(commandBuffer) - 1u)) {
            commandBuffer[commandIndex++] = c;
        } else {
            commandIndex = 0u;
        }
    }
}

static void Timers_Init(void)
{
    OPTION_REG = 0x02u; /* Timer0 internal clock, prescaler 1:8 */
    TMR0 = 6u;           /* approx. 1 ms at 8 MHz */
    INTCONbits.T0IF = 0;
    INTCONbits.T0IE = 1;

    T1CON = 0x00u;       /* Timer1 clock = Fosc/4, prescaler 1:1 */
    TMR1H = 0x63u;       /* first overflow after 20 ms */
    TMR1L = 0xC0u;
    PIR1bits.TMR1IF = 0;
    PIE1bits.TMR1IE = 1;
    T1CONbits.TMR1ON = 1;

    INTCONbits.PEIE = 1;
    INTCONbits.GIE = 1;
}

void __interrupt() ISR(void)
{
    if (INTCONbits.T0IF && INTCONbits.T0IE) {
        TMR0 = 6u;
        INTCONbits.T0IF = 0;
        systemMs++;
    }

    if (PIR1bits.TMR1IF && PIE1bits.TMR1IE) {
        uint16_t interval;
        uint16_t preload;
        PIR1bits.TMR1IF = 0;
        if (servoHighPhase == 0u) {
            PORTDbits.RD0 = 1;
            interval = servoPulseTicks;
            servoHighPhase = 1u;
        } else {
            PORTDbits.RD0 = 0;
            interval = (uint16_t)(SERVO_FRAME_TICKS - servoPulseTicks);
            servoHighPhase = 0u;
        }
        preload = (uint16_t)(65536UL - (uint32_t)interval);
        TMR1H = (uint8_t)(preload >> 8);
        TMR1L = (uint8_t)(preload & 0xFFu);
    }
}

static void Hardware_Init(void)
{
    OSCCON = 0x71u; /* internal oscillator 8 MHz */
    while (!OSCCONbits.HTS) { }

    ANSEL = 0x02u;  /* AN1 only: KY-024 AO on RA1, pin 3 */
    ANSELH = 0x00u;
    CM1CON0 = 0x00u;
    CM2CON0 = 0x00u;

    TRISAbits.TRISA1 = 1;
    TRISCbits.TRISC3 = 1;
    TRISCbits.TRISC4 = 1;
    TRISCbits.TRISC6 = 0;
    TRISCbits.TRISC7 = 1;

    TRISDbits.TRISD0 = 0; /* servo signal, pin 19 */
    TRISDbits.TRISD1 = 0; /* buzzer transistor, pin 20 */
    TRISDbits.TRISD2 = 0; /* LED 1, pin 21 */
    TRISDbits.TRISD3 = 0; /* LED 2, pin 22 */
    PORTD = 0x00u;

    ADCON1 = 0x80u; /* right justified, VDD/VSS references */
    UART_Init();
    I2C_Init();
    Timers_Init();
}

void main(void)
{
    uint32_t lastSample = 0u;
    uint32_t pressureRaw = 0u;
    uint32_t temperatureRaw = 0u;
    uint16_t hall = 0u;
    int16_t ax = 0, ay = 0, az = 0;
    int16_t gx = 0, gy = 0, gz = 0;

    Hardware_Init();
    Buzzer_Beep(180u); /* power-on acoustic beacon */

    bmeReady = BME280_Init();
    mpuReady = MPU6050_Init();

    if (bmeReady) UART_SendCalibration();
    else UART_WriteText("ERR=BME\r\n");

    if (!mpuReady) UART_WriteText("ERR=MPU\r\n");

    lastSample = GetSystemMs();

    while (1) {
        uint32_t now;
        uint8_t bmeSampleOk = bmeReady;
        uint8_t mpuSampleOk = mpuReady;
        UART_ProcessCommands();
        Buzzer_Update();
        now = GetSystemMs();

        if ((uint32_t)(now - lastSample) >= 250u) {
            lastSample += 250u;

            if (bmeReady) {
                if (!BME280_ReadRaw(&pressureRaw, &temperatureRaw)) {
                    pressureRaw = 0u;
                    temperatureRaw = 0u;
                    bmeSampleOk = 0u;
                }
            }

            if (mpuReady) {
                if (!MPU6050_ReadRaw(&ax, &ay, &az, &gx, &gy, &gz)) {
                    ax = ay = az = gx = gy = gz = 0;
                    mpuSampleOk = 0u;
                }
            }

            hall = ADC_Read_KY024();
            UART_SendRaw(pressureRaw, temperatureRaw, hall, ax, ay, az, gx, gy, gz,
                         bmeSampleOk, mpuSampleOk);
        }
    }
}