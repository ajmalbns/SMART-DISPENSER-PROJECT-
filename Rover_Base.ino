#include <SoftwareSerial.h>
// === ROVER BASE v1.0 ===
// Flash to Arduino Uno
#define ESP_RX_PIN 11
#define ESP_TX_PIN 13
SoftwareSerial espSerial(ESP_RX_PIN, ESP_TX_PIN);
#define ENA 5
#define IN1 6
#define IN2 7
#define IN3 8
#define IN4 9
#define ENB 10
#define IR_LEFT  A0
#define IR_RIGHT A1
#define TRIG_PIN 2
#define ECHO_PIN 3
#define BASE_SPEED 150
#define TURN_SPEED 180
#define MIN_DIST_CM 15
enum RoverState { IDLE, MOVING, OBSTACLE_PAUSE };
RoverState state = IDLE;
String inputBuffer = "";
void setup() {
  Serial.begin(115200); espSerial.begin(9600);
  int pins[]={ENA,IN1,IN2,IN3,IN4,ENB};
  for(int p:pins){pinMode(p,OUTPUT);digitalWrite(p,LOW);}
  pinMode(IR_LEFT,INPUT); pinMode(IR_RIGHT,INPUT);
  pinMode(TRIG_PIN,OUTPUT); pinMode(ECHO_PIN,INPUT);
  Serial.println("ROVER BASE READY");
}
void loop() {
  while(espSerial.available()>0){char c=espSerial.read();if(c=='\n'||c=='>'){parseHS(inputBuffer);inputBuffer="";}else if(c!='<'&&c!='\r')inputBuffer+=c;}
  while(Serial.available()>0){char c=Serial.read();if(c=='\n'||c=='>'){parseHS(inputBuffer);inputBuffer="";}else if(c!='<'&&c!='\r')inputBuffer+=c;}
  if(state==MOVING){
    long d=dist();
    if(d>0&&d<MIN_DIST_CM){stopM();state=OBSTACLE_PAUSE;return;}
    bool L=digitalRead(IR_LEFT),R=digitalRead(IR_RIGHT);
    if(L&&R){stopM();state=IDLE;espSerial.println("<ARRIVED>");delay(2000);}
    else if(!L&&!R)fwd(BASE_SPEED);
    else if(L&&!R)turnL(TURN_SPEED);
    else if(!L&&R)turnR(TURN_SPEED);
  } else if(state==OBSTACLE_PAUSE){
    if(dist()==0||dist()>MIN_DIST_CM+5)state=MOVING;
    delay(100);
  }
}
void parseHS(String m){
  if(m.startsWith("MOVE:")){Serial.println("[LINK] En route: "+m.substring(5));state=MOVING;espSerial.println("<ACK>");}
  else if(m=="DONE"||m=="<DONE>"){Serial.println("[LINK] Done, returning.");fwd(BASE_SPEED);delay(600);state=MOVING;}
}
long dist(){digitalWrite(TRIG_PIN,LOW);delayMicroseconds(2);digitalWrite(TRIG_PIN,HIGH);delayMicroseconds(10);digitalWrite(TRIG_PIN,LOW);long d=pulseIn(ECHO_PIN,HIGH,30000);return d==0?0:d*0.034/2;}
void fwd(int s){digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);analogWrite(ENA,s);digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW);analogWrite(ENB,s);}
void turnL(int s){digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);analogWrite(ENA,s);digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW);analogWrite(ENB,s);}
void turnR(int s){digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);analogWrite(ENA,s);digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH);analogWrite(ENB,s);}
void stopM(){digitalWrite(IN1,LOW);digitalWrite(IN2,LOW);analogWrite(ENA,0);digitalWrite(IN3,LOW);digitalWrite(IN4,LOW);analogWrite(ENB,0);}
