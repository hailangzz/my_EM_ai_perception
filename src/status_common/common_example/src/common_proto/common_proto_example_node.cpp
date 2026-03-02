#include "common_proto/module_status.pb.h"
#include <ros/ros.h>
#include "common/file.h"
#include <google/protobuf/text_format.h>
#include <fstream>
int main(int argc, char** argv) {
  common::ModuleConfig module_config;
  module_config.set_module_name("example");
  module_config.set_publish_rate(10);
  common::Status* status = new common::Status;
  status->set_level(common::Status::fatal);
  status->set_descr("test");
  module_config.mutable_status()->insert({0, *status});
  module_config.mutable_status()->insert({1, *status});
  module_config.mutable_status()->insert({2, *status});
  module_config.mutable_status()->insert({3, *status});
  module_config.mutable_status()->insert({4, *status});
  

  std::string str_proto_test1;
	google::protobuf::TextFormat::PrintToString(module_config, &str_proto_test1);
	std::ofstream file_proto_test1;
  std::string file_name = yjh_common_module::File::GetPackagePath("common_example")+"/config/proto.yaml";
	file_proto_test1.open(file_name, std::ios::out| std:: ios_base::ate);

	if (!file_proto_test1.is_open())
	{
	    fprintf(stderr, "open file_proto_test1.cfg fail\n");
	    return -1;
	}
	file_proto_test1 << str_proto_test1;
	file_proto_test1.flush();
	file_proto_test1.close();

  return 0;
}