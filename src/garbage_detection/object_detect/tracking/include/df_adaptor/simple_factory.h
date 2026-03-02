#pragma once

#include <stdio.h>
#include "df_adaptor/dragonfly_datasource.h"
#include "df_adaptor/dragonfly_dataset_parser.h"
#include "df_adaptor/dragonfly_rt_through_network.h"
#ifdef BUILD_ON_JETSON
#include "df_adaptor/dragonfly_rtdata.h"
#endif

namespace PIAUTO {
namespace dragonfly {
namespace adaptor {

enum DATA_MODE {
  DATA_MODE_OFFLINE,
  DATA_MODE_ONLINE,
  DATA_MODE_ONLINE_DECOUPLED
};
struct DataConfig {
  std::string data_path = "";
  bool gps_enable = false;
  std::string gps_cfg_device = "";
  DATA_MODE mode = DATA_MODE_ONLINE_DECOUPLED;
};

class AbstractFactory {

 public:
  AbstractFactory();

  virtual ~AbstractFactory();

 public:
  virtual std::shared_ptr<DragonflyDataSource> createProduct(DataConfig cfg) = 0;
};

class SimpleFactory : public AbstractFactory {

 public:
  SimpleFactory();

  ~SimpleFactory();

 public:
  std::shared_ptr<DragonflyDataSource> createProduct(DataConfig cfg);
};

}
}
}
