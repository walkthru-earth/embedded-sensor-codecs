// Must not compile under -Werror. answer_expected() is [[nodiscard]], so a
// dropped window state is a warning.

#include "embedded_sensor_codecs/pms_frame.h"

int main() {
  embedded_sensor_codecs::plantower::Parser parser{};
  parser.note_command_sent(embedded_sensor_codecs::plantower::encode_sleep());
  parser.answer_expected();
  return 0;
}
