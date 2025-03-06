//#include <Wire.h>
#include <LiquidCrystal_I2C.h>  //LCD-Display
#include <mcp2515.h>            //CAN-Shield
#include <SPI.h>                
#include <math.h>               //Mathematical algorithms
#include <MatrixMath.h>         //Matrix calculations

/*
CAN-Messages:
"a1,2,3,4,5,6,7z"
For angles (-13,10,90): a-2268,1745,15708,4,5,6,7z
1..2: LINAK; 1:X-angle; 2:Y-angle
3..8: Cubemars; 3:Z-angle (P), 4:v, 5:kp, 6:kd, 7:t
*/

//Definition of Components
// LCD-Display: address to 0x27 for a 16 chars and 2 line display
LiquidCrystal_I2C lcd(0x27, 16, 2);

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

  //Geometrical properties of tripod
    float MpMa = 570.0;       // Height in meters (real: 650)
    float MaA = 350.0;        // Radius of the base circle on the adapter plate in mm
    float MpP = 650.0;        // Radius of the base circle on the plateau (base plate) in mm
    float L_init = 533.0;      // Initial length of the linear actuators in mm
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
  //Empty matrices for calculations
    mtx_type MaA1[3][1];
    mtx_type MaA2[3][1];
    mtx_type MaA3[3][1];
    mtx_type R_alpha[3][3];
    mtx_type R_beta[3][3];
    mtx_type MaA1_y[3][1];
    mtx_type MaA2_y[3][1];
    mtx_type MaA3_y[3][1];
    mtx_type MaA1_x[3][1];
    mtx_type MaA2_x[3][1];
    mtx_type MaA3_x[3][1];
    mtx_type MaA1_O[3][1];
    mtx_type MaA2_O[3][1];
    mtx_type MaA3_O[3][1];
    mtx_type P1A1[3][1];
    mtx_type P2A2[3][1];
    mtx_type P3A3[3][1];
  //Transformed angles (if there was no z-angle)
    float angle_x_rad_trans; 
    float angle_y_rad_trans;  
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

  //init general Matrices for inverse transformation
    MaA1[0][0] = 0;
    MaA1[1][0] = MaA;
    MaA1[2][0] = 0;
    MaA2[0][0] = -0.5*MaA*sqrt(3);
    MaA2[1][0] = -0.5*MaA;
    MaA2[2][0] = 0;
    MaA3[0][0] = 0.5*MaA*sqrt(3);
    MaA3[1][0] = -0.5*MaA;
    MaA3[2][0] = 0;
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
}

void loop() {
    Serial.print("hierangekomen");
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
    LINAK_Transformation();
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
  //Transformation from 3 angles to linear parameters of linear motors.
  void LINAK_Transformation() {
    //Transformation of the roll and pitch relatively to the yaw
    angle_x_rad_trans = angle_x_rad * cos(angle_z_rad)-angle_y_rad*sin(angle_z_rad);
    angle_y_rad_trans = angle_x_rad * sin(angle_z_rad)+angle_y_rad*cos(angle_z_rad);

    //Set limitation of angle to avoid damage
    angle_x_rad_trans = constrain(angle_x_rad_trans,-angle_limit,angle_limit);
    angle_y_rad_trans = constrain(angle_y_rad_trans,-angle_limit,angle_limit);

    // --- Definition of the connection vectors ---
    // 2. Definition of rotation matrices
    R_alpha[0][0] = 1;  R_alpha[0][1] = 0;                  R_alpha[0][2] = 0;
    R_alpha[1][0] = 0;  R_alpha[1][1] = cos(angle_x_rad_trans);   R_alpha[1][2] = -sin(angle_x_rad_trans);
    R_alpha[2][0] = 0;  R_alpha[2][1] = sin(angle_x_rad_trans);   R_alpha[2][2] = cos(angle_x_rad_trans);
    
    R_beta[0][0] = cos(angle_y_rad_trans);       R_beta[0][1] = 0;   R_beta[0][2] = sin(angle_y_rad_trans);
    R_beta[1][0] = 0;                            R_beta[1][1] = 1;   R_beta[1][2] = 0;
    R_beta[2][0] = -sin(angle_y_rad_trans);      R_beta[2][1] = 0;   R_beta[2][2] = cos(angle_y_rad_trans);  


    // 3. Rotation of the direction vectors around the x and y axes
    //x axis
    Matrix.Multiply((mtx_type*)R_beta, (mtx_type*)MaA1,3,3,1,(mtx_type*)MaA1_y);
    Matrix.Multiply((mtx_type*)R_beta, (mtx_type*)MaA2,3,3,1,(mtx_type*)MaA2_y);
    Matrix.Multiply((mtx_type*)R_beta, (mtx_type*)MaA3,3,3,1,(mtx_type*)MaA3_y);
    //y axis
    Matrix.Multiply((mtx_type*)R_alpha, (mtx_type*)MaA1_y,3,3,1,(mtx_type*)MaA1_x);
    Matrix.Multiply((mtx_type*)R_alpha, (mtx_type*)MaA2_y,3,3,1,(mtx_type*)MaA2_x);
    Matrix.Multiply((mtx_type*)R_alpha, (mtx_type*)MaA3_y,3,3,1,(mtx_type*)MaA3_x);

    //4. Addition of a height offset to each direction vector
    MaA1_O[0][0]= MaA1_x[0][0];
    MaA1_O[1][0]= MaA1_x[1][0];
    MaA1_O[2][0]= MaA1_x[2][0]+MpMa;

    MaA2_O[0][0]= MaA2_x[0][0];
    MaA2_O[1][0]= MaA2_x[1][0];
    MaA2_O[2][0]= MaA2_x[2][0]+MpMa;

    MaA3_O[0][0]= MaA3_x[0][0];
    MaA3_O[1][0]= MaA3_x[1][0];
    MaA3_O[2][0]= MaA3_x[2][0]+MpMa;

    // 5. Calculating the connection vector (for each motor)
    P1A1[0][0] = MaA1_O[0][0];
    P1A1[1][0] = MaA1_O[1][0]-float(MpP);
    P1A1[2][0] = MaA1_O[2][0];

    P2A2[0][0] = MaA2_O[0][0] + (0.5 * MpP * sqrt(3));
    P2A2[1][0] = MaA2_O[1][0] + (0.5 * MpP);
    P2A2[2][0] = MaA2_O[2][0];

    P3A3[0][0] = MaA3_O[0][0] - (0.5 * MpP * sqrt(3));
    P3A3[1][0] = MaA3_O[1][0] + (0.5 * MpP);
    P3A3[2][0] = MaA3_O[2][0];

    // Determination of the drive lengths from the magnitude of the connection vectors ---
    LINAK_out_1 = 10*(sqrt((P1A1[0][0]*P1A1[0][0])+(P1A1[1][0]*P1A1[1][0])+(P1A1[2][0]*P1A1[2][0]))-L_init);
    LINAK_out_2 = 10*(sqrt((P2A2[0][0]*P2A2[0][0])+(P2A2[1][0]*P2A2[1][0])+(P2A2[2][0]*P2A2[2][0]))-L_init);
    LINAK_out_3 = 10*(sqrt((P3A3[0][0]*P3A3[0][0])+(P3A3[1][0]*P3A3[1][0])+(P3A3[2][0]*P3A3[2][0]))-L_init);

    Serial.print("Angles constrained:");
    Serial.print(angle_x_rad_trans*180/3.1415); Serial.print(" | ");
    Serial.println(angle_y_rad_trans*180/3.1415);
    Serial.print("Positions calc: ");
    Serial.print(LINAK_out_1); Serial.print(" | ");
    Serial.print(LINAK_out_2); Serial.print(" | ");
    Serial.println(LINAK_out_3);

    LINAK_out_1 = constrain(LINAK_out_1, 0, 2500);
    LINAK_out_2 = constrain(LINAK_out_2, 0, 2500);
    LINAK_out_3 = constrain(LINAK_out_3, 0, 2500);
  }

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
    v_des = 0;//constrain(v_in, V_MIN, V_MAX); 
    kp_des = 30;//constrain(kp_in, KP_MIN, KP_MAX); 
    kd_des = 3;//constrain(kd_in, KD_MIN, KD_MAX); 
    t_des = 0;//constrain(t_in, T_MIN, T_MAX);
  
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
    Cube__des_pos.data[6] = 0X37;//((kd_des_int &0xF) << 4) | (kp_des_int >> 8);
    Cube__des_pos.data[7] = 0XFF;//t_des_int &0xFF;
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

//// LCD Display functions
  // Start LCD-Display
  void LCD_start(){
    // initialize the lcd
    lcd.init();
    // Turn on the LCD screen backlight
    lcd.backlight();
    LCD_Message("Program started");
    // Kurze verzÃ¶gerung
    delay(500);
  }
  // Display characters on first line of LCD display
  void LCD_Message(String input1) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print(input1);
  }
  // Display 2 characters on both lines of LCD display
  void LCD_Message_2(String input1, String input2) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print(input1);

    lcd.setCursor(0, 1);
    lcd.print(input2);
  }
  // Display 4 characters on each quater
  void LCD_Message_4(String input1, String input2, String input3 ,String input4) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print(input1);

    lcd.setCursor(7, 0);
    lcd.print(input2);

    lcd.setCursor(0, 1);
    lcd.print(input3);

    lcd.setCursor(7, 1);
    lcd.print(input4);
  }





