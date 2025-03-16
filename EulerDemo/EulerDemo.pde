import processing.serial.*;

PFont font;
Serial serial;
String inString = "0 0 0\n";  // Input string from serial port

float yaw = 0.0f;
float pitch = 0.0f;
float roll = 0.0f;
float yawOffset = 180.0f;


PShape plane;

public void setup() {
  // Setup graphics
  size(1080, 720, P3D);
  //smooth();
  //noStroke();
  //frameRate(60);
  plane = loadShape("Boeing_787.obj");
  plane.scale(200);
  
  // Load font
  font = loadFont("Univers-66.vlw");
  textFont(font);
  // List all the available serial ports:
  printArray(Serial.list());
  // Open the port you are using at the rate you want:
  serial = new Serial(this, Serial.list()[0], 115200);
  serial.bufferUntil('\n');
}

public void draw() {
  background(0);
  lights();

  String[] q = splitTokens(inString);
  yaw = float(q[0]);
  pitch = float(q[1]);
  roll = float(q[2]);
  
  //yaw = (yaw - yawOffset)%360.0;
  
  pushMatrix();
  translate(width/2, height/1.5, -200);
  
  //rotateY(PI);
  rotateX(PI);
  pushMatrix();

  float phi = radians(roll);
  float theta = radians(pitch);
  float psi = radians(yaw);
  
  rotateY(psi);
  rotateX(-theta);
  rotateZ(phi);


   shape(plane);
  popMatrix();

  popMatrix();
  textFont(font, 60);
  fill(255);
  textAlign(LEFT);


  // Output angles
  
  translate(10, height - 10);
  textAlign(LEFT);
  text("Yaw: " + ((int) yaw), 0, 0);
  text("Pitch: " + ((int) pitch), 500, 0);
  text("Roll: " + ((int) roll), 1000, 0);
  
  

}

void serialEvent(Serial p) {
  inString = p.readString();
}
