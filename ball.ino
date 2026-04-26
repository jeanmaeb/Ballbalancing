#include <avr/io.h>

//////////////////// SERVO //////////////////
#define SERVO PB1  // OC1A = D9

void servo_init()
{
    DDRB |= (1<<SERVO);  // set servo pin as output

    // Timer1: Fast PWM, TOP=ICR1, 50Hz for servo
    TCCR1A |= (1<<COM1A1) | (1<<WGM11);
    TCCR1B |= (1<<WGM13) | (1<<WGM12) | (1<<CS11); // prescaler = 8
    ICR1 = 39999;  // 50Hz PWM
}

void servo_write(float angle)
{
    // Map 0–180 deg to 1–2 ms pulse
    OCR1A = 2000 + (angle * 2000.0 / 180.0); // 2000–4000 counts
}

//////////////////// ULTRASONIC //////////////////
#define TRIG PD6
#define ECHO PD5

//  microsecond delay (~1us per iteration)
void delay_us(int us)
{
    int i,j;
    for(i=0;i<us;i++)
        for(j=0;j<2;j++);
}

long getDistance()
{
    long count = 0;

    // TRIG pulse
    PORTD &= ~(1<<TRIG);
    for(volatile int i=0;i<10;i++);  // ~5 us
    PORTD |= (1<<TRIG);
    for(volatile int i=0;i<20;i++);  // ~10 us
    PORTD &= ~(1<<TRIG);

    // Wait for echo HIGH
    while(!(PIND & (1<<ECHO)));

    // Count loop cycles
    while(PIND & (1<<ECHO))
        count++;

    // Convert experimentally to cm
    long distance = count / 63;  
    return distance;
}

//////////////////// FUZZY KP //////////////////
float fuzzyKP(float e)
{
    float ae = (e<0)? -e : e;

    if(ae<1) return 0.5;
    else if(ae<4) return 1.0;
    else return 20.0;
}

//////////////////// UART //////////////////
void UART_init()
{
    int ubrr = 103; // 9600 baud for 16MHz
    UBRR0H = (ubrr>>8);
    UBRR0L = ubrr;
    UCSR0B = (1<<TXEN0);  // Enable transmitter
    UCSR0C = (1<<UCSZ01) | (1<<UCSZ00); // 8-bit data
}

void UART_sendChar(char data)
{
    while(!(UCSR0A & (1<<UDRE0)));
    UDR0 = data;
}

void UART_sendString(char *str)
{
    while(*str) UART_sendChar(*str++);
}

void UART_sendNumber(long num)
{
    char buf[10];
    int i=0;

    if(num==0){UART_sendChar('0'); return;}
    if(num<0){UART_sendChar('-'); num=-num;}

    while(num>0){ buf[i++] = (num%10)+'0'; num/=10; }
    while(i>0) UART_sendChar(buf[--i]);
}

//////////////////// SOFTWARE DELAY //////////////////
void delay_ms(int ms)
{
    int i;
    for(i=0;i<ms;i++)
        delay_us(1000);
}

//////////////////// MAIN //////////////////
int main(void)
{
    // Port directions
    DDRD |= (1<<TRIG);    // TRIG output
    DDRD &= ~(1<<ECHO);   // ECHO input

    UART_init();
    servo_init();

    servo_write(90);  // center servo

    float setpoint = 24;  // desired ball position in cm
    float error;
    float kp;
    float control;
    float servo_angle;

    while(1)
    {
        long distance = getDistance();  // read sensor

        error = setpoint - distance;
        kp = fuzzyKP(error);
        control = kp * error;

        servo_angle = 90 + control;

        if(servo_angle <0) servo_angle = 160;
        if(servo_angle > 160) servo_angle = 0;

        servo_write(servo_angle);

        // Print info
        UART_sendString("Distance: ");
        UART_sendNumber(distance);
        UART_sendString(" cm  Servo: ");
        UART_sendNumber((long)servo_angle);
        UART_sendString("\r\n");

        delay_ms(25);  // control loop ~40Hz
    }
}