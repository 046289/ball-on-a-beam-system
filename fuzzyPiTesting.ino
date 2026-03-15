#define F_CPU 16000000UL
#include <avr/io.h>

/* ================= MACROS ================= */
#define ABS(x)        ((x) < 0 ? -(x) : (x))
#define CLAMP(x,l,h)  ((x) < (l))*(l) + ((x) >= (l) && (x) <= (h))*(x) + ((x) > (h))*(h)

/* ================= CONSTANTS ================= */
#define CENTER_POS     15.0f
#define SERVO_CENTER   90
#define LOOP_DELAY_MS  6

/* ================= ULTRASONIC ================= */
#define TRIG_DDR   DDRD
#define TRIG_PORT  PORTD
#define TRIG_PIN   PD7

#define ECHO_DDR   DDRB
#define ECHO_PINR  PINB
#define ECHO_PIN   PB0

/* ================= TIME (POLLED) ================= */
unsigned long ms_count = 0;
unsigned long us_count = 0;
uint8_t last_tcnt0 = 0;

/* ================= CONTROL ================= */
float error;
float integral = 0;
float Kp_base = 2.0f;
float Ki = 0.03f;
float Kp;

/* ================= FILTER ================= */
float distFiltered = CENTER_POS;
float alpha = 0.45f;

/* ================= SERVO ================= */
float servoCmd = SERVO_CENTER;
float servoFiltered = SERVO_CENTER;

/* ================= FAILSAFE ================= */
float lastValidDist = CENTER_POS;
unsigned long lastEchoTime = 0;

/* ================= TIMER0 – POLLED millis / micros ================= */
void time_update(void)
{
    uint8_t t = TCNT0;
    uint8_t diff = t - last_tcnt0;
    last_tcnt0 = t;

    us_count += diff * 4;
    ms_count += (us_count >= 1000);
    us_count -= (us_count >= 1000) * 1000;
}

unsigned long millis(void)
{
    time_update();
    return ms_count;
}

unsigned long micros(void)
{
    time_update();
    return ms_count * 1000UL + us_count;
}

void delay_ms(unsigned int ms)
{
    unsigned long start = millis();
    while ((millis() - start) < ms);
}

void delay_us(unsigned int us)
{
    unsigned long start = micros();
    while ((micros() - start) < us);
}

/* =================================================
   TIMER1 – SERVO PWM
   ================================================= */
void servo_init(void)
{
    DDRB |= (1 << PB1);
    TCCR1A = (1 << COM1A1) | (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
    ICR1 = 40000;
}

void servo_write(int angle)
{
    angle = CLAMP(angle, 0, 180);
    OCR1A = (1000 + ((unsigned long)angle * 1000UL) / 180UL) * 2;
}

/* =================================================
   ULTRASONIC (NO if/else)
   ================================================= */
float readUltrasonic(void)
{
    TRIG_PORT &= ~(1 << TRIG_PIN);
    delay_us(2);
    TRIG_PORT |= (1 << TRIG_PIN);
    delay_us(10);
    TRIG_PORT &= ~(1 << TRIG_PIN);

    unsigned long t0 = micros();
    while (!(ECHO_PINR & (1 << ECHO_PIN)) * ((micros() - t0) < 20000));
    unsigned long t1 = micros();
    while ((ECHO_PINR & (1 << ECHO_PIN)) * ((micros() - t1) < 20000));

    unsigned long dur = micros() - t1;
    float d = dur * 0.01715f;

    return (d > 4 && d < 30) * d + !(d > 4 && d < 30) * (-1);
}

/* =================================================
   FUZZY P (LOOKUP, NO if/else)
   ================================================= */
void fuzzyP(float e)
{
    float ae = ABS(e);

    const float table[5] = {0.9f, 1.2f, 1.7f, 2.3f, 2.3f};
    int idx =
        (ae > 1) +
        (ae > 3) +
        (ae > 6);

    Kp = Kp_base * table[idx];
    Kp *= 1.0f - 0.35f * (ae < 1.0f);
    Kp = CLAMP(Kp, 0.8f, 4.5f);
}

/* =================================================
   ERROR SHAPING
   ================================================= */
float shapeError(float e)
{
    float ae = ABS(e);
    return e * (1 - (ae < 1)) + (e * ae * 0.8f) * (ae < 1);
}

/* =================================================
   DYNAMIC SLEW
   ================================================= */
float dynamicSlew(float e)
{
    float ae = ABS(e);
    return
        0.4f +
        0.8f * (ae > 0.6f) +
        2.3f * (ae > 1.5f) +
        2.5f * (ae > 3.0f) +
        2.0f * (ae > 6.0f);
}

/* =================================================
   MAIN
   ================================================= */
int main(void)
{
    TCCR0A = 0;
    TCCR0B = (1 << CS01) | (1 << CS00);

    TRIG_DDR |= (1 << TRIG_PIN);
    ECHO_DDR &= ~(1 << ECHO_PIN);

    servo_init();
    servo_write(SERVO_CENTER);
    lastEchoTime = millis();

    while (1)
    {
        float rawDist = readUltrasonic();
        lastValidDist = (rawDist > 0) * rawDist + !(rawDist > 0) * lastValidDist;
        lastEchoTime = (rawDist > 0) * millis() + !(rawDist > 0) * lastEchoTime;

        int timeout = (millis() - lastEchoTime) > 60;
        servo_write(timeout * SERVO_CENTER + !timeout * servoFiltered);
        integral *= (timeout * 0.9f + !timeout);

        distFiltered = alpha * lastValidDist + (1 - alpha) * distFiltered;
        error = CENTER_POS - distFiltered;

        fuzzyP(error);

        integral += error * 0.02f * (ABS(error) < 1);
        integral *= (ABS(error) < 1) * 0.997f + (ABS(error) >= 1) * 0.85f;
        integral = CLAMP(integral, -2.5f, 2.5f);

        float output = Kp * shapeError(error) + Ki * integral;
        float target = CLAMP(SERVO_CENTER + output, 30, 150);

        float slew = dynamicSlew(error);
        servoCmd += CLAMP(target - servoCmd, -slew, slew);
        servoFiltered = 0.6f * servoCmd + 0.4f * servoFiltered;

        servo_write((int)servoFiltered);
        delay_ms(LOOP_DELAY_MS);
    }
}
