import processing.serial.*;

PFont font;
Serial serial;
String inString = "0 0 0\n";  // Input string from serial port

float yaw = 0.0f;
float pitch = 0.0f;
float roll = 0.0f;

PShape plane;

public void setup() {
  size(1080, 720, P3D); //set up window

  plane = loadShape("Boeing_787.obj"); //load object
  plane.scale(200); //set scale
  
  font = loadFont("Univers-66.vlw"); //load font
  textFont(font); //set font
  
  printArray(Serial.list());// List available serial ports
  serial = new Serial(this, Serial.list()[0], 115200);// Open port at 115200
  serial.bufferUntil('\n'); //read an entire line into buffer
}

public void draw() {
  background(0); //set black background
  lights(); //set standard lighing

  String[] q = splitTokens(inString); //tokenize incoming string (yaw, pitch, roll)
  yaw = float(q[0]); 
  pitch = float(q[1]);
  roll = float(q[2]);

  pushMatrix();
  translate(width/2, height/1.5, -200); //position object
  rotateX(PI); //initial object rotation
  pushMatrix();

  //convert to radians
  float phi = radians(roll);
  float theta = radians(pitch);
  float psi = radians(yaw);
  
  //rotate object
  rotateY(psi);
  rotateX(-theta);
  rotateZ(phi);
  shape(plane);
  popMatrix();
  popMatrix();


  textFont(font, 60);//set text font and size
  fill(255); //set white text

  //align text
  translate(10, height - 10);
  textAlign(LEFT); 

  //print text
  text("Yaw: " + ((int) yaw), 0, 0);
  text("Pitch: " + ((int) pitch), 500, 0);
  text("Roll: " + ((int) roll), 1000, 0);
}

//read string from serial port
void serialEvent(Serial p) {
  inString = p.readString();
}
