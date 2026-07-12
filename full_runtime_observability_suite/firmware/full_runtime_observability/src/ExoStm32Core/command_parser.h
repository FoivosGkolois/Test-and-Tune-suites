#pragma once

#include <Arduino.h>

#include "types.h"

namespace exo {

struct ProtocolCommandFlags {
  bool request_hello = false;
  bool request_state = false;
  bool start_telem = false;
  bool stop_telem = false;
};

void initializeCommandParser();
bool readCommandFromStream(Stream& input, CommandRequest& command, RuntimeParameters& parameters);
bool readCommandFromStream(Stream& input,
                           CommandRequest& command,
                           RuntimeParameters& parameters,
                           ProtocolCommandFlags& protocol_flags);

}  // namespace exo
