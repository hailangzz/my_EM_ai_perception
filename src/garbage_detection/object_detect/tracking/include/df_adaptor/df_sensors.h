#pragma once
#include <iostream>
#include <string.h>
#include <sys/time.h>

#include <msg_utils/pi_msg_adaptor.h>
#include <msg_utils/pi_msg_com.h>
#include <glog/logging.h>

namespace PIAUTO {
  namespace dragonfly {
    namespace adaptor {

      class DragonFlySensor {
      public:
        enum SensorStatus{
          SENSOR_ERROR=0,
          SENSOR_RUNING=1
        };
        enum ErrorCode{
          IMU_ERROR=-1,
          IMAGE_ERROR=-2,
          CONNECTION_ERROR=-3,
          UNRESPONSE_ERROR=-4,
          UNKNOW_ERROR=-5
        };
        SensorStatus status = SENSOR_RUNING;
        ErrorCode error_code;
        bool have_responded = false;
        DragonFlySensor(std::string sensor_ip) {
          pub_ptr = std::make_shared<PIAUTO::msg::Requester<DFCTRAL>>("dfctrl", sensor_ip + ":2222");
          ip = sensor_ip.substr(6); // rm "tcp://"
        }
        ~DragonFlySensor(){
          pub_ptr = nullptr;
        }

        bool Open() {
          DFCTRAL msg;
          msg.cmd = CMDType::SEND_DATA_START;
          pub_ptr->request(msg);

          usleep(10 * 1000);
          LOG(ERROR) << " Open DragonFlySensor";
          return true;
        }


        bool Close() {
          DFCTRAL msg;
          msg.cmd = CMDType::SEND_DATA_STOP;
          pub_ptr->request(msg);

          usleep(10 * 1000);
          LOG(INFO) << " Close DragonFlySensor";
          return true;
        }

        bool GetStatus() {
          //LOG(ERROR) << " GetStatus 0\n";
          DFCTRAL msg;
          msg.cmd = CMDType::GET_STATUS;
          have_responded = false;
          int rc = pub_ptr->request(msg, [&](DFCTRAL& msg){
            have_responded = true;
            //std::cout << "request callback"
            //   << " reply_data:" << msg.reply_data
            //   << std::endl;
            if(msg.reply_data < 0){
              LOG(ERROR) << " sensor status [ERROR], reply_data:" << status;
              status = SensorStatus::SENSOR_ERROR;
              switch(msg.reply_data) {
                case -1:
                  error_code = ErrorCode::IMU_ERROR;
                  break;
                case -2:
                  error_code = ErrorCode::IMAGE_ERROR;
                  break;
                default:
                  error_code = ErrorCode::UNKNOW_ERROR;
                  LOG(ERROR) << " unknow reply_data";
                  break;
              }
            }else{
              LOG(INFO) << " sensor status [OK], reply_data:" << status;
              status = SensorStatus::SENSOR_RUNING;
            }

          });

          LOG(INFO) << " get Status: rc=" << rc;
          //std::cout << "request ret, rc=" << rc
          //     << " reply_data:" << msg.reply_data
          //     << std::endl;
          if(rc < 0){
            // -1:request error
            status = SensorStatus::SENSOR_ERROR;
            error_code = ErrorCode::CONNECTION_ERROR;
            LOG(ERROR) << " sensor check request error";
          }
          //LOG(ERROR) << " GetStatus 2\n";

          // todo wait_until responded or timeout
          usleep(100 * 1000);
          if(!have_responded){
            status = SensorStatus::SENSOR_ERROR;
            error_code = ErrorCode::UNRESPONSE_ERROR;
            LOG(ERROR) << " sensor check unresponse error";
          }
          LOG(INFO) << " get Status:" << status;
          return true;
        }

        void Check() {
          // check connection
          //LOG(ERROR) << " sensor check connection, ip:" << ip;
          bool ret = PIAUTO::msg::PIMsgAdaptor::checkNetworkConnection(ip.c_str());
          if(!ret){
            LOG(ERROR) << " sensor check disconnected\n";
            status = SensorStatus::SENSOR_ERROR;
            error_code = ErrorCode::CONNECTION_ERROR;
          }else{
            ////LOG(ERROR) << " sensor check connected\n";
            // check sensor status
            GetStatus();
            //LOG(ERROR) << " sensor check connected: after GetStatus\n";
          }

          //LOG(ERROR) << " sensor check exit\n";
          return;
        }

      private:
        std::shared_ptr<PIAUTO::msg::Requester<DFCTRAL>> pub_ptr;
        std::string ip;
      };

    }
  }
}
