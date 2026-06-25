#define s0 8
#define s1 9
#define s2 10
#define s3 11
#define out 12
int ledPin = 2; 

int red, green, blue;

void setup() {
  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, HIGH); // LEDs of the sensor. Low for off, High for on

  pinMode(s0, OUTPUT);
  pinMode(s1, OUTPUT);
  pinMode(s2, OUTPUT);
  pinMode(s3, OUTPUT);
  pinMode(out, INPUT);

  Serial.begin(115200); // Match this with Python script baud rate in the function inputs

  digitalWrite(s0, HIGH);
  digitalWrite(s1, HIGH);
}

void loop() {
  // Red Data
  digitalWrite(s2, LOW);
  digitalWrite(s3, LOW);
  red = GetData();

  // Blue Data
  digitalWrite(s2, LOW);
  digitalWrite(s3, HIGH);
  blue = GetData();

  // Green data
  digitalWrite(s2, HIGH);
  digitalWrite(s3, HIGH);
  green = GetData();

//  This is just for debug, comment it if it is necessary 
  Serial.print("Red:"); Serial.print(red);
  Serial.print(", Blue:"); Serial.print(blue);
  Serial.print(", Green:"); Serial.println(green);

  // kind of an average of white values
if (red >= 100 && red <= 300 &&
    blue >= 50 && blue <= 150 &&
    green >= 40 && green <= 150) {
  Serial.println("White");
} else {
  Serial.println("Other");
}

  delay(100); // Delay between reads
}

int GetData() {
  return pulseIn(out, LOW);
}
