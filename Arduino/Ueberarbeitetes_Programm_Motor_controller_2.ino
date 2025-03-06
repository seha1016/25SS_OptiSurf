//#include <Wire.h>
#include <mcp2515.h>            //CAN-Shield
#include <SPI.h>                
#include <math.h>               //Mathematical algorithms
#include <Ethernet.h>

// Definition Ethernet
byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress ip(192, 168, 1, 100);
EthernetServer server(80);

//Dummys
int a, z, drehmotor = 0;

/*
CAN-Messages:
"a1,2,3,4,5,6,7z"
For angles (-13,10,90): a-2268,1745,15708,4,5,6,7z
1..2: LINAK; 1:X-angle; 2:Y-angle
3..8: Cubemars; 3:Z-angle (P), 4:v, 5:kp, 6:kd, 7:t
*/

//Definition of Components
/// CAN-Communication
  const int SPI_CS_PIN = 53; //Pin 10 for Uno & Pin 53 for Mega
  MCP2515 mcp2515(SPI_CS_PIN);  //CAN-connection as object
  MCP2515 mcp2515_LIN(53);
  MCP2515 mcp2515_CUBE(49);
  //CAN messages to send and receive
    struct can_frame LINAK_Order;
    struct can_frame LINAK_Clear_error;
    struct can_frame LINAK_Answer;
    struct can_frame LINAK_Stop;
    struct can_frame Cube__des_pos;
    struct can_frame Cube__start_pos;
    struct can_frame Cube_enter_motor;
    struct can_frame Cube_exit_motor;
    struct can_frame Cube_set_origin;
    struct can_frame 
;
    struct can_frame canMsg;
    struct can_frame canMsg_des;
  byte can_wait_time = 5; //Small waiting times to save correct sending of messages


/// Cubemars Settings
  // Value Limits regarding CubeMars recommendation
    float P_MIN= -12.5f;
    float P_MAX= 12.5f;
    float V_MIN= -8;
    float V_MAX= 8;
    float KP_MIN= 0;
    float KP_MAX= 500;
    float KD_MIN= 0;
    float KD_MAX= 5;
    float T_MIN= -144;
    float T_MAX= 144;

  // Variables
    int p_in;
    int v_in; 
    int kp_in;
    int kd_in;
    int t_in;

    float p_des;
    float v_des; 
    float kp_des;
    float kd_des;
    float t_des;
    
     unsigned int p_des_int;
     unsigned int v_des_int; 
     unsigned int kp_des_int;
     unsigned int kd_des_int;
     unsigned int t_des_int;


///Serial transmitting protocol settings
    const char checkLetterStart = 'a'; //First letter of Serial message
    const char checkLetterEnd = 'z'; //Last letter of Serial position Message
    const float Multiplicator = 1000.0; //Multiplicator to calculate 
  //Input-Values from serial message
    int angle_x_in;
    int angle_y_in;
    int angle_z_in;
  //angles in radiant
    float angle_x_rad;
    float angle_y_rad;
    float angle_z_rad=0;

///LINAK Motor Settings
  // CAN-ID's
    int32_t id_LINAK_order_1=0x98EFC800; // extended Address: C8 (200)
    int32_t id_LINAK_order_2=0x98EFD200; // extended Address: D2 (210)
    int32_t id_LINAK_order_3=0x98EFDC00; // extended Address: DC (220)

    int32_t id_LINAK_answer_1=0x98FF00C8; // extended Address: C8 (200)
    int32_t id_LINAK_answer_2=0x98FF00D2; // extended Address: D2 (210)
    int32_t id_LINAK_answer_3=0x98FF00DC; // extended Address: DC (220)


  //Limitation of angle to avoid damage of tripod joints
    float angle_limit = 12.0;
  //Use response of each motor
    int position_reply_LINAK_1 = 0;
    int position_reply_LINAK_2 = 0;
    int position_reply_LINAK_3 = 0;
  //Check if CAN-replys are correct
    bool got_position_LINAK1, got_position_LINAK2, got_position_LINAK3;
  // Minimum difference between target and current position to move the motor
    int LINAK_comparator_threshold = 50; // 10 = 1mm


///Matrix calculations for tripod
  //Output signals (Extension length of each motor)
    uint16_t LINAK_out_1;
    uint16_t LINAK_out_2;
    uint16_t LINAK_out_3;


/// Setup function
void setup() {
  //Start serial connection
  Serial.begin(115200); 

  //Wait for serial connection
  while(!Serial){};

  //Initiate both CAN-Shields
  mcp2515_LIN.reset();
  mcp2515_LIN.setBitrate(CAN_500KBPS, MCP_8MHZ); //Wichtig hier die 8MHZ um die 1000KBPS zu erreichen
  mcp2515_LIN.setNormalMode();
  mcp2515_CUBE.reset();
  mcp2515_CUBE.setBitrate(CAN_1000KBPS, MCP_8MHZ); //Wichtig hier die 8MHZ um die 1000KBPS zu erreichen
  mcp2515_CUBE.setNormalMode();

  Serial.println("CAN init ok! Program started");
  //Set fixed Bytes for CAN messages
  
  LINAK_Order.can_dlc = 8;
  LINAK_Order.data[2] = 0xFA;
  LINAK_Order.data[3] = 0xFA;
  LINAK_Order.data[4] = 0xFB;
  LINAK_Order.data[5] = 0xFB;
  LINAK_Order.data[6] = 0xFF;
  LINAK_Order.data[7] = 0xFF;

  LINAK_Clear_error.can_dlc = 8;
  LINAK_Clear_error.data[0] = 0x00;
  LINAK_Clear_error.data[1] = 0xFB;    
  LINAK_Clear_error.data[2] = 0xFB;
  LINAK_Clear_error.data[3] = 0xFB;
  LINAK_Clear_error.data[4] = 0xFF;
  LINAK_Clear_error.data[5] = 0xFF;
  LINAK_Clear_error.data[6] = 0xFF;
  LINAK_Clear_error.data[7] = 0xFF;

  LINAK_Stop.can_dlc = 8;
  LINAK_Stop.data[0] = 0x03;
  LINAK_Stop.data[1] = 0xFB;    
  LINAK_Stop.data[2] = 0xFB;
  LINAK_Stop.data[3] = 0xFB;
  LINAK_Stop.data[4] = 0xFF;
  LINAK_Stop.data[5] = 0xFF;
  LINAK_Stop.data[6] = 0xFF;
  LINAK_Stop.data[7] = 0xFF;
    
  Cube__des_pos.can_id  = 0x02;
  Cube__des_pos.can_dlc = 8;

  Cube_enter_motor.can_id  = 0x02;
  Cube_enter_motor.can_dlc = 8;
  Cube_enter_motor.data[0] = 0xFF;
  Cube_enter_motor.data[1] = 0xFF;
  Cube_enter_motor.data[2] = 0xFF;
  Cube_enter_motor.data[3] = 0xFF;
  Cube_enter_motor.data[4] = 0xFF;
  Cube_enter_motor.data[5] = 0xFF;
  Cube_enter_motor.data[6] = 0xFF;
  Cube_enter_motor.data[7] = 0xFC;

  Cube_set_origin.can_id  = 0x02;
  Cube_set_origin.can_dlc = 8;
  Cube_set_origin.data[0] = 0xFF;
  Cube_set_origin.data[1] = 0xFF;
  Cube_set_origin.data[2] = 0xFF;
  Cube_set_origin.data[3] = 0xFF;
  Cube_set_origin.data[4] = 0xFF;
  Cube_set_origin.data[5] = 0xFF;
  Cube_set_origin.data[6] = 0xFF;
  Cube_set_origin.data[7] = 0xFE;

  //    Cube_set_origin.can_id  = 0x02;
  //    Cube_set_origin.can_dlc = 8;
  //    Cube_set_origin.data[0] = 0x7F;
  //    Cube_set_origin.data[1] = 0xFF;
  //    Cube_set_origin.data[2] = 0x7F;
  //    Cube_set_origin.data[3] = 0xF0;
  //    Cube_set_origin.data[4] = 0xF5;
  //    Cube_set_origin.data[5] = 0x33;
  //    Cube_set_origin.data[6] = 0x37;
  //    Cube_set_origin.data[7] = 0xFF;
  
  Cube_exit_motor.can_id  = 0x02;
  Cube_exit_motor.can_dlc = 8;
  Cube_exit_motor.data[0] = 0xFF;
  Cube_exit_motor.data[1] = 0xFF;
  Cube_exit_motor.data[2] = 0xFF;
  Cube_exit_motor.data[3] = 0xFF;
  Cube_exit_motor.data[4] = 0xFF;
  Cube_exit_motor.data[5] = 0xFF;
  Cube_exit_motor.data[6] = 0xFF;
  Cube_exit_motor.data[7] = 0xFD;

  angle_limit = angle_limit/180*3.1415;

  LINAK_Stop.can_id = id_LINAK_order_1;
  mcp2515_LIN.sendMessage(&LINAK_Stop);
  delay(can_wait_time);
  LINAK_Stop.can_id = id_LINAK_order_2;
  mcp2515_LIN.sendMessage(&LINAK_Stop);
  delay(can_wait_time);
  LINAK_Stop.can_id = id_LINAK_order_3;
  mcp2515_LIN.sendMessage(&LINAK_Stop);

  //Start cubemars motor
  //Cubemars_EnterMotorMode(); //set CubeMars Motor Mode to MIT Mode
  //Cubemars_Zero(); //Driving the CubeMars Actuator to basis position of 0 degrees
  Cubemars_Start();

  // Setup Ethernet communication
  Ethernet.begin(mac, ip);
  server.begin();
  Serial.print("Server läuft auf: ");
  Serial.println(Ethernet.localIP());
}


void loop() {
  Serial.print("hier angekommen");

  EthernetClient client = server.available();
    if (client) {
      String request = "";
      while (client.connected()) {
        if (client.available()) {
          char c = client.read();
          request += c;
          if (c == '\n') break;  // Erste Zeile der HTTP-Anfrage auslesen
        }
      }

      if (request.indexOf("GET /update?data=") != -1) {
          parseRequest(request);
      }

      // HTTP-Antwort senden
      client.println("HTTP/1.1 200 OK");
      client.println("Content-Type: text/plain");
      client.println("Connection: close");
      client.println();
      client.println("Ich habe Werte aktualisiert!");

      client.stop();
    }
//    p_des =  0.0;
//    Serial.println(p_des);
//    v_des = 0;//constrain(v_in, V_MIN, V_MAX); 
//    kp_des = 30;//constrain(kp_in, KP_MIN, KP_MAX); 
//    kd_des = 1;//constrain(kd_in, KD_MIN, KD_MAX); 
//    t_des = 0;//constrain(t_in, T_MIN, T_MAX);
//    p_des_int = float_to_uint(p_des, P_MIN, P_MAX, 16);   
//    Serial.println(p_des_int);      
//    v_des_int = float_to_uint(v_des, V_MIN, V_MAX, 12);
//    kp_des_int = float_to_uint(kp_des, KP_MIN, KP_MAX, 12);
//    kd_des_int = float_to_uint(kd_des, KD_MIN, KD_MAX, 12);
//    t_des_int = float_to_uint(t_des, T_MIN, T_MAX, 12);        
//    Cube__start_pos.can_id  = 0x02;
//    Cube__start_pos.can_dlc = 8;
//    Cube__start_pos.data[0] = p_des_int >> 8; 
//    Cube__start_pos.data[1] = p_des_int & 0xFF;
//    Cube__start_pos.data[2] = v_des_int >> 4;
//    Cube__start_pos.data[3] = ((v_des_int &0xF) << 4) | (kp_des_int >> 8);
//    Cube__start_pos.data[4] = kp_des_int &0xFF;
//    Cube__start_pos.data[5] = kd_des_int >> 4;
//    Cube__start_pos.data[6] = 0X37;//((kd_des_int &0xF) << 4) | (kp_des_int >> 8);
//    Cube__start_pos.data[7] = 0XFF;//t_des_int &0xFF;
//
//
//mcp2515_CUBE.sendMessage(&Cube__start_pos);


//Serial.println("new");
//  
//  //Check for CAN message and save to global parameters
  LINAK_Unpack_CAN_reply();
  
  //Check for new serial message. If received, start main parts of the program
  if(Serial_Receive()){
    //Cubemars_Pack_CAN(); //send-command is implemented in function at the end of sketch
    LINAK_Pack_CAN();

    Cubemars_Send_CAN();

    //Show last send positions
    //LCD_Message_4(String(LINAK_out_1),String(LINAK_out_2),String(LINAK_out_3),"00");
    Serial.print("Position reply: "); 
    Serial.print(position_reply_LINAK_1); Serial.print(" | ");
    Serial.print(position_reply_LINAK_2); Serial.print(" | ");
    Serial.println(position_reply_LINAK_3);    
  }
}


// Ethernet functions
void parseRequest(String request) {
  int startIndex = request.indexOf("data=") + 5;
  int endIndex = request.indexOf(' ', startIndex);
  if (endIndex == -1) endIndex = request.length();
  
  String data = request.substring(startIndex, endIndex);
  splitValues(data);
  
  Serial.println("");
  Serial.println("Neue Werte:");
  Serial.print("a: "); Serial.println(a);
  Serial.print("LINAK_out_1: "); Serial.println(LINAK_out_1);
  Serial.print("LINAK_out_2: "); Serial.println(LINAK_out_2);
  Serial.print("LINAK_out_3: "); Serial.println(LINAK_out_3);
  Serial.print("drehmotor: "); Serial.println(drehmotor);
  Serial.print("z: "); Serial.println(z);
}

// Funktion zum Zerlegen der Werte aus der Zeichenkette
void splitValues(String data) {
  int start = 0;
  int commaIndex;

  commaIndex = data.indexOf(',', start);
  a = data.substring(start, commaIndex).toInt();
  start = commaIndex + 1;

  commaIndex = data.indexOf(',', start);
  LINAK_out_1 = data.substring(start, commaIndex).toInt();
  start = commaIndex + 1;

  commaIndex = data.indexOf(',', start);
  LINAK_out_2 = data.substring(start, commaIndex).toInt();
  start = commaIndex + 1;

  commaIndex = data.indexOf(',', start);
  LINAK_out_3 = data.substring(start, commaIndex).toInt();
  start = commaIndex + 1;

  commaIndex = data.indexOf(',', start);
  drehmotor = data.substring(start, commaIndex).toInt();
  start = commaIndex + 1;

  z = data.substring(start).toInt();
}



////General functions
unsigned int float_to_uint(float x, float x_min, float x_max, float bits){
  //convert a float to an unsigned int, given range and number of bits  ///
  float span = x_max-x_min;
  float offset = x_min;
  unsigned int pgg=0;

  if(bits ==12){
    pgg= (unsigned int)((x-offset)*4095.0/span);
  }
  if(bits ==16){
    pgg= (unsigned int)((x-offset)*65535.0/span);
  }
  return pgg;
}

float uint_to_float(unsigned int x_int, float x_min, float x_max, int bits){
  /// converts unsigned int to float, given range and number of bits ///
  float span = x_max - x_min;
  float offset = x_min;
  float pgg = 0;

  if (bits == 12){
    pgg = ((float)x_int)*span/4095.0 + offset;
  }
  if (bits == 16){
    pgg = ((float)x_int)*span/65535.0 + offset;
  }
  return pgg;
}


//Receive Serial Message for all Motors
bool Serial_Receive(){
  //While serial buffer has data inside it
  while(Serial.available()>0){
    // Wenn der Buchstabe "A" als Beginn der Nachricht gelesen wurde:
    if(Serial.read() == checkLetterStart){
      // Read integers and save in Variables
      angle_x_in= Serial.parseInt();
      angle_y_in= Serial.parseInt();
      angle_z_in= Serial.parseInt();
      v_in = Serial.parseInt();
      kp_in = Serial.parseInt();
      kd_in = Serial.parseInt();
      t_in = Serial.parseInt();
      // Check if last letter was correct.
      if(Serial.read() == checkLetterEnd){
        //empty remaining buffer
        while(Serial.available()>0){
          Serial.read();
        }
        //Apply multiplication factor
        angle_x_rad = angle_x_in/Multiplicator;
        angle_y_rad = angle_y_in/Multiplicator;
        angle_z_rad = angle_z_in/Multiplicator;
        v_in = v_in/Multiplicator;
        kp_in = kp_in/Multiplicator;
        kd_in = kd_in/Multiplicator;
        t_in = t_in/Multiplicator;

        Serial.println("Message received via Serial and converted.");
        return true;
      }
    }
  }
  return false;
}

////LINAK Functions
void LINAK_Unpack_CAN_reply(){
  if (mcp2515_LIN.readMessage(&LINAK_Answer) == MCP2515::ERROR_OK) { // If Message was received
    int ID = LINAK_Answer.can_id;
    //Separate by ID of each motor
    if(ID == 200){
      position_reply_LINAK_1 = (LINAK_Answer.data[1] << 8) | LINAK_Answer.data[0];
      return;        
    } else if(ID == 210){
      position_reply_LINAK_2 = (LINAK_Answer.data[1] << 8) | LINAK_Answer.data[0];
      return;
    } else if(ID == 220){
      position_reply_LINAK_3 = (LINAK_Answer.data[1] << 8) | LINAK_Answer.data[0];
      return;
    }
    else{ //Error message if a message cant be assigned to a motor (wrong ID).
      Serial.print("Incorrect ID not assigned: "); Serial.println(ID);
      return;
    }
  }
}

//Pack and send CAN-Message for target position
void LINAK_Pack_CAN(){
  //Clear Errors of all 3 motors
    delay(can_wait_time);
    LINAK_Clear_error.can_id = id_LINAK_order_1;
    mcp2515_LIN.sendMessage(&LINAK_Clear_error);
    delay(can_wait_time);
    LINAK_Clear_error.can_id = id_LINAK_order_2;
    mcp2515_LIN.sendMessage(&LINAK_Clear_error);
    delay(can_wait_time);
    LINAK_Clear_error.can_id = id_LINAK_order_3;
    mcp2515_LIN.sendMessage(&LINAK_Clear_error);

  //Send input Position to all 3 Motors by changing only ID and Position (MSB and LSB to data[0] and data[1]) of each message.
  if(abs(LINAK_out_1-position_reply_LINAK_1) > LINAK_comparator_threshold){
    delay(can_wait_time);
    LINAK_Order.can_id = id_LINAK_order_1;
    LINAK_Order.data[0] = (LINAK_out_1 & 0xFF);
    LINAK_Order.data[1] = (LINAK_out_1 >> 8);
    mcp2515_LIN.sendMessage(&LINAK_Order);
  }
  if(abs(LINAK_out_2-position_reply_LINAK_2) > LINAK_comparator_threshold){
    delay(can_wait_time);
    LINAK_Order.can_id = id_LINAK_order_2;
    LINAK_Order.data[0] = (LINAK_out_2 & 0xFF);
    LINAK_Order.data[1] = (LINAK_out_2 >> 8);
    mcp2515_LIN.sendMessage(&LINAK_Order);
  }

  if(abs(LINAK_out_3-position_reply_LINAK_3) > LINAK_comparator_threshold){
    delay(can_wait_time);
    LINAK_Order.can_id = id_LINAK_order_3;
    LINAK_Order.data[0] = (LINAK_out_3 & 0xFF);
    LINAK_Order.data[1] = (LINAK_out_3 >> 8);
    mcp2515_LIN.sendMessage(&LINAK_Order);
  }
  //Control sent values
    /*
    Serial.print("Set values sent to LINAKS: ");
    Serial.print(LINAK_out_1);
    Serial.print(" | ");
    Serial.print(LINAK_out_2);
    Serial.print(" | ");
    Serial.println(LINAK_out_3);
    */
}

//// Cubemars actor
//Start Motor
void Cubemars_Start(){
  mcp2515_CUBE.sendMessage(&Cube_exit_motor); //Enter the Controlling Mode
  delay(100);
  mcp2515_CUBE.sendMessage(&Cube_enter_motor); //Enter the Controlling Mode
  delay(100);
  mcp2515_CUBE.sendMessage(&Cube_set_origin);//Set the Origin to 0
  delay(100);
  mcp2515_CUBE.sendMessage(&Cube_set_origin);//Set the Origin to 0
  delay(100);
  mcp2515_CUBE.sendMessage(&Cube_set_origin);//Set the Origin to 0
  delay(100);
  mcp2515_CUBE.sendMessage(&Cube_enter_motor); //Enter the Controlling Mode
  delay(100);                                                                 
  mcp2515_CUBE.sendMessage(&Cube_enter_motor); //Enter the Controlling Mode
  delay(100);
}


//Pack and send CAN-Message
void Cubemars_Send_CAN(){
  /// limit data to be within bounds ///
  p_des =  constrain(angle_z_rad, P_MIN, P_MAX); //Hier war vorher noch ein angle_z_in// Evtl. muss der Winkel auf den passenden Wertebereich erweitert werden
  Serial.println(p_des);
  Serial.println(angle_z_rad);
  v_des = 0;      //constrain(v_in, V_MIN, V_MAX); 
  kp_des = 30;    //constrain(kp_in, KP_MIN, KP_MAX); 
  kd_des = 3;     //constrain(kd_in, KD_MIN, KD_MAX); 
  t_des = 0;      //constrain(t_in, T_MIN, T_MAX);

  /// convert floats to unsigned ints ///
  p_des_int = float_to_uint(p_des, P_MIN, P_MAX, 16);         
  v_des_int = float_to_uint(v_des, V_MIN, V_MAX, 12);
  kp_des_int = float_to_uint(kp_des, KP_MIN, KP_MAX, 12);
  kd_des_int = float_to_uint(kd_des, KD_MIN, KD_MAX, 12);
  t_des_int = float_to_uint(t_des, T_MIN, T_MAX, 12);
  Serial.println(p_des_int);
  //Pack CAN frame
  Cube__des_pos.data[0] = p_des_int >> 8; 
  Cube__des_pos.data[1] = p_des_int & 0xFF;
  Cube__des_pos.data[2] = v_des_int >> 4;
  Cube__des_pos.data[3] = ((v_des_int &0xF) << 4) | (kp_des_int >> 8);
  Cube__des_pos.data[4] = kp_des_int &0xFF;
  Cube__des_pos.data[5] = kd_des_int >> 4;
  Cube__des_pos.data[6] = 0X37;     //((kd_des_int &0xF) << 4) | (kp_des_int >> 8);
  Cube__des_pos.data[7] = 0XFF;     //t_des_int &0xFF;
  //Send Pos Message
  mcp2515_CUBE.sendMessage(&Cube__des_pos);

  if (mcp2515_CUBE.readMessage(&canMsg) == MCP2515::ERROR_OK) {
    Serial.print(canMsg.can_id, HEX); // print ID
    Serial.print(" "); 
    Serial.print(canMsg.can_dlc, HEX); // print DLC
    Serial.print(" ");
    for (int i = 0; i<canMsg.can_dlc; i++)  {  // print the data
      Serial.print(canMsg.data[i],HEX);
      Serial.print(" ");
    }
  }
  Serial.println();
}