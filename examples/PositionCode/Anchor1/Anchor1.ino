/*
   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

/* 
 * StandardRTLSAnchorMain_TWR.ino
 * 
 * This is an example master anchor in a RTLS using two way ranging ISO/IEC 24730-62_2013 messages
 */

//For communication between dws1000 position 
#include <DW1000Ng.hpp>
#include <DW1000NgUtils.hpp>
#include <DW1000NgRanging.hpp>
#include <DW1000NgRTLS.hpp>

//For wifi connection between the esp32 for sending the position to the msp432
#include <WiFi.h>
#include <esp_now.h> 



typedef struct Position {
    double x;
    double y;
} Position;

// connection pins
#if defined(ESP8266)
const uint8_t PIN_SS = 21;
#else
const uint8_t PIN_RST = 27;
const uint8_t PIN_SS = 21; // spi select pin
#endif

// Extended Unique Identifier register. 64-bit device identifier. Register file: 0x01
const char EUI[] = "AA:BB:CC:DD:EE:FF:00:01";

//EUI's for tag1 and tag2, 
//This is used to check which tag is sending the blink frame
const byte tag1_eui[8] = {0x05, 0x00, 0xFF, 0xEE, 0xDD, 0xCC, 0xBB, 0xAA};
const byte tag2_eui[8] = {0x06, 0x00, 0xFF, 0xEE, 0xDD, 0xCC, 0xBB, 0xAA};
int active_tag = 0; 

struct LatestPositions {
  String tag;
  float x;
  float y; 
}; 

LatestPositions latestPositions[] = {
  {"tag1", 0.0, 0.0},
  {"tag2", 0.0, 0.0}
}; 

Position position_self = {0, 0}; 
Position position_B = {0, 0.8128 };
Position position_C = {1.0668, 0.4318}; 

double range_self;
double range_B;
double range_C;

boolean received_B = false;
boolean received_C = false; 
uint32_t active_session_started_ms = 0; 
const uint32_t ACTIVE_SESSION_TIMEOUT_MS = 40; // 0.04 seconds timeout for active session

byte target_eui[8];
byte tag1_shortAddress[] = {0x05, 0x00};
byte tag2_shortAddress[] = {0x06, 0x00};

byte anchor_b[] = {0x02, 0x00};
uint16_t next_anchor = 2;
byte anchor_c[] = {0x03, 0x00};

device_configuration_t DEFAULT_CONFIG = {
    false,
    true,
    true,
    true,
    false,
    SFDMode::STANDARD_SFD,
    Channel::CHANNEL_5,
    DataRate::RATE_850KBPS,
    PulseFrequency::FREQ_16MHZ,
    PreambleLength::LEN_256,
    PreambleCode::CODE_3
};

frame_filtering_configuration_t ANCHOR_FRAME_FILTER_CONFIG = {
    false,
    false,
    true,
    false,
    false,
    false,
    false,
    true /* This allows blink frames */
};

void setup() {
    // DEBUG monitoring
    Serial.setTxBufferSize(1024); // Increase the TX buffer size for Serial
    Serial.begin(115200);
    
    Serial.println(F("### DW1000Ng-arduino-ranging-anchorMain ###"));
    // initialize the driver
    #if defined(ESP8266)
    DW1000Ng::initializeNoInterrupt(PIN_SS);
    #else
    DW1000Ng::initializeNoInterrupt(PIN_SS, PIN_RST);
    #endif
    Serial.println(F("DW1000Ng initialized ..."));
    // general configuration
    DW1000Ng::applyConfiguration(DEFAULT_CONFIG);
    DW1000Ng::enableFrameFiltering(ANCHOR_FRAME_FILTER_CONFIG);
    
    DW1000Ng::setEUI(EUI);

    DW1000Ng::setPreambleDetectionTimeout(64);
    DW1000Ng::setSfdDetectionTimeout(273);
    DW1000Ng::setReceiveFrameWaitTimeoutPeriod(5000);

    DW1000Ng::setNetworkId(RTLS_APP_ID);
    DW1000Ng::setDeviceAddress(1);
	
    DW1000Ng::setAntennaDelay(16436);
    
    Serial.println(F("Committed configuration ..."));
    // DEBUG chip info and registers pretty printed
    char msg[128];
    DW1000Ng::getPrintableDeviceIdentifier(msg);
    Serial.print("Device ID: "); Serial.println(msg);
    DW1000Ng::getPrintableExtendedUniqueIdentifier(msg);
    Serial.print("Unique ID: "); Serial.println(msg);
    DW1000Ng::getPrintableNetworkIdAndShortAddress(msg);
    Serial.print("Network ID & Device Address: "); Serial.println(msg);
    DW1000Ng::getPrintableDeviceMode(msg);
    Serial.print("Device mode: "); Serial.println(msg);    
}

/* using https://math.stackexchange.com/questions/884807/find-x-location-using-3-known-x-y-location-using-trilateration */
void calculatePosition(double &x, double &y) {

    /* This gives for granted that the z plane is the same for anchor and tags */
    double A = ( (-2*position_self.x) + (2*position_B.x) );
    double B = ( (-2*position_self.y) + (2*position_B.y) );
    double C = (range_self*range_self) - (range_B*range_B) - (position_self.x*position_self.x) + (position_B.x*position_B.x) - (position_self.y*position_self.y) + (position_B.y*position_B.y);
    double D = ( (-2*position_B.x) + (2*position_C.x) );
    double E = ( (-2*position_B.y) + (2*position_C.y) );
    double F = (range_B*range_B) - (range_C*range_C) - (position_B.x*position_B.x) + (position_C.x*position_C.x) - (position_B.y*position_B.y) + (position_C.y*position_C.y);

    x = (C*E-F*B) / (E*A-B*D);
    y = (C*D-A*F) / (B*D-A*E);
}

void loop() {


    if (active_tag !=0 && static_cast<uint32_t>(millis() - active_session_started_ms) > ACTIVE_SESSION_TIMEOUT_MS) {
        Serial.println("Active session timed out. Resetting active tag.");
        active_tag = 0;
        received_B = false;
        received_C = false;
        active_session_started_ms = 0;
    }

    if(DW1000NgRTLS::receiveFrame()){
        size_t recv_len = DW1000Ng::getReceivedDataLength();
        if (recv_len == 0) return; 
        byte recv_data[recv_len];
        DW1000Ng::getReceivedData(recv_data, recv_len);


        if(recv_data[0] == BLINK) {
            if (recv_len < 10) return; 
            //check which tag is sending the blink/ requesting their position 
            if (memcmp(&recv_data[2], tag1_eui, 8) == 0 and active_tag == 0) {
                active_tag = 1; 
                received_B = false; 
                received_C = false; 
                active_session_started_ms = millis();
                DW1000NgRTLS::transmitRangingInitiation(&recv_data[2], tag1_shortAddress);
            } else if (memcmp(&recv_data[2], tag2_eui, 8) == 0 and active_tag == 0) {
                active_tag = 2;
                received_B = false; 
                received_C = false; 
                active_session_started_ms = millis();
                DW1000NgRTLS::transmitRangingInitiation(&recv_data[2], tag2_shortAddress);
            } else  { 

                return; 
            }
            
            DW1000NgRTLS::waitForTransmission();

            RangeAcceptResult result = DW1000NgRTLS::anchorRangeAccept(NextActivity::RANGING_CONFIRM, next_anchor);
            if(!result.success){
                active_tag = 0; // Reset active tag on failure 
                received_B = false; 
                received_C = false; 
                active_session_started_ms = 0; 
                return;
            } 
            range_self = result.range;

            String rangeString = "Range: "; rangeString += range_self; rangeString += " m";
            rangeString += "\t RX power: "; rangeString += DW1000Ng::getReceivePower(); rangeString += " dBm";
            Serial.println(rangeString);

        } else if(recv_len >= 12 && recv_data[9] == 0x60) {
            double range = static_cast<double>(DW1000NgUtils::bytesAsValue(&recv_data[10],2) / 1000.0);
            String rangeReportString = "Range from: "; rangeReportString += recv_data[7];
            rangeReportString += " = "; rangeReportString += range;
            Serial.println(rangeReportString);


            if (active_tag ==0 ) return; 
            if(recv_data[7] == anchor_b[0] && recv_data[8] == anchor_b[1]) {
                range_B = range;
                received_B = true;
            } else if(recv_data[7] == anchor_c[0] && recv_data[8] == anchor_c[1]){
                range_C = range;
                received_C = true; 
            } else {
                return; 
            }




            if (received_B && received_C) { 
                double x,y;
                calculatePosition(x,y);
                String positioning = ""; 
                if (active_tag ==1) {
                    positioning += "Found position for tag1 - x: ";
                } else if (active_tag == 2){
                    positioning += "Found position for tag2 - x: ";
                }
               
                positioning += x; positioning +=" y: ";
                positioning += y;
                Serial.println(positioning);
                received_B = false;
                received_C = false;
                if (active_tag == 1) {
                    latestPositions[0].x = x;
                    latestPositions[0].y = y;
                } else if (active_tag == 2) {
                    latestPositions[1].x = x;
                    latestPositions[1].y = y;
                }
                active_tag = 0; // reset active tag after processing position
                active_session_started_ms = 0; 

            }
        }
    }

    
}