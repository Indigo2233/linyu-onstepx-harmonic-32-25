#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "../OnStepX/src/telescope/mount/linyu/Y57Position.h"
#include "../OnStepX/src/telescope/mount/linyu/RaDriveReply.h"
#include "../OnStepX/src/telescope/mount/linyu/RaDriveWaveform.h"

// Exact GPIO39 edges from the six captures, including the malformed second 0x31.
static void verifyReportedWaveforms() {
  struct Fixture {
    uint8_t code;
    const char* levels;
    std::vector<uint8_t> bytes;
  };
  const Fixture captures[] = {
    {0x31, "L1 H1 L45 H145 L717 H106 L83 H133 L301 H233 L178 H117 L79 H466 L47 H144 L190 H115 L516 H231 L179 H116 L79 H253 L1 H1 L54 H141 L72 H254 L54",
     {0x01, 0x31, 0x2F, 0x30, 0x6B}},
    {0x3A, "L46 H144 L717 H107 L200 H114 L80 H361 L172 H117 L79 H253 L600 H107 L83 H252 L54 H141 L71 H255 L53",
     {0x01, 0x3A, 0x03, 0x6B}},
    {0x36, "L46 H144 L716 H107 L201 H237 L55 H259 L176 H117 L79 H133 L720 H107 L934 H107 L935 H107 L935 H107 L200 H114 L80 H133 L407 H107 L83 H252 L54 H141 L71 H255 L53",
     {0x01, 0x36, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x6B}},
    {0x1F, "L46 H144 L717 H107 L82 H570 L280 H110 L934 H107 L83 H465 L171 H349 L1 H1 L281 H110 L199 H115 L198 H114 L306 H110 L81 H133 L301 H110 L81 H253 L53 H141 L72 H255 L53",
     {0x01, 0x1F, 0x00, 0xCF, 0x24, 0x14, 0x6B}},
    {0x31, "L1 H1 L45 H144 L717 H107 L83 H132 L301 H234 L178 H116 L80 H466 L47 H143 L190 H116 L515 H232 L178 H117 L79 H253 H53 H141 L1 H1 L72 H255 L53",
     {0x01, 0x31, 0x2F, 0x30, 0x6F}},
    {0x3A, "L46 H144 L1 H1 L717 H107 L200 H115 L80 H360 L172 H118 L78 H253 L600 H107 L83 H252 L54 H141 L71 H255 L54",
     {0x01, 0x3A, 0x03, 0x6B}},
  };
  for (const auto& fixture : captures) {
    std::vector<RaDriveRun> runs;
    const char* first = fixture.levels;
    while (*first) {
      char* next;
      runs.push_back({uint16_t(std::strtol(first + 1, &next, 10)), *first == 'H'});
      first = *next == ' ' ? next + 1 : next;
    }
    size_t length;
    uint8_t frame[8];
    assert(decodeRaDriveWaveform(runs.data(), runs.size(), frame, length));
    assert(length == fixture.bytes.size() && std::equal(frame, frame + length, fixture.bytes.begin()));
    RaDriveReply reply;
    assert(reply.accept(1, fixture.code, frame, length) == (fixture.bytes.back() == 0x6B));
    if (fixture.code == 0x31 && fixture.bytes.back() == 0x6B) assert(reply.word() == 12080);
    if (fixture.code == 0x1F) assert(!Y57::supportedHardware(reply.word(2)));
  }
}

static void verifyY57Frames() {
  RaDriveReply reply;
  const uint8_t version[] = {1, 0x1F, 0x01, 0x2C, 0x14, 0x1E, 0x6B};
  assert(reply.accept(1, RaDriveReply::versionCode, version, sizeof(version)));
  assert(reply.word() == 300 && Y57::supportedHardware(reply.word(2)));
  const uint8_t volts[] = {1, 0x38, 0x0B, 0xB8, 0x6B};
  assert(reply.accept(1, RaDriveReply::batteryCode, volts, sizeof(volts)));
  assert(reply.word() == 3000);
  const uint8_t options[] = {1, 0x1A, 0x06, 0, 0x6B};
  assert(reply.accept(1, RaDriveReply::optionsCode, options, sizeof(options)));
  assert(Y57::unitsPerTurn(reply.flags()) == 65536);
  assert(!reply.accept(2, RaDriveReply::optionsCode, options, sizeof(options)));
  const uint8_t health[] = {1, 0x3B, 3, 0x6B};
  assert(reply.accept(1, RaDriveReply::healthCode, health, sizeof(health)));
  const uint8_t status[] = {1, 0x3A, 0x83, 0x6B};
  assert(reply.accept(1, RaDriveReply::statusCode, status, sizeof(status)));
  assert(reply.flags() & RaDriveReply::restartFlag);
  uint8_t position[] = {1, 0x36, 1, 0, 0x02, 0, 0, 0x6B};
  assert(reply.accept(1, RaDriveReply::positionCode, position, sizeof(position)));
  assert(reply.position() == -131072);
  position[2] = 2;
  assert(!reply.accept(1, RaDriveReply::positionCode, position, sizeof(position)));
  assert(!reply.accept(1, RaDriveReply::positionCode, position, sizeof(position) - 1));
}

static void verifyY57Position() {
  constexpr uint8_t modeX = 0x04;
  constexpr uint8_t modeEmm = 0x06;
  assert(Y57::axisDegrees(10800, modeX) == 9.0);
  assert(Y57::axisDegrees(-196608, modeEmm) == -9.0);
  long steps = 0;
  assert(Y57::restoreSteps(10800, modeX, -1, 90, -180, 180, steps) && steps == -76800);
  assert(Y57::restoreSteps(-196608, modeEmm, -1, 90, -180, 180, steps) && steps == 76800);
  assert(Y57::restoreSteps(1, modeX, 1, 90, -180, 180, steps) && steps == 7);
  assert(Y57::restoreSteps(-1, modeX, 1, 90, -180, 180, steps) && steps == -7);
  assert(!Y57::restoreSteps(108001, modeX, 1, 90, -180, 180, steps));
  assert(!Y57::restoreSteps(0xFFFFFFFF, modeEmm, 1, 90, -180, 180, steps));
  assert(!Y57::restoreSteps(0, modeEmm, 0, 90, -180, 180, steps));

  assert(Y57::calibrationDirection(180, modeX, Y57::calibrationSteps) == 1);
  assert(Y57::calibrationDirection(-3277, modeEmm, Y57::calibrationSteps) == -1);
  assert(!Y57::calibrationDirection(0, modeX, Y57::calibrationSteps));
  assert(!Y57::calibrationDirection(1440, modeX, Y57::calibrationSteps));  // 16 instead of 128 microsteps
  assert(!Y57::calibrationDirection(180, modeX, 0));
  assert(Y57::supportedOptions(modeX) && Y57::supportedOptions(modeEmm));
  assert(!Y57::supportedOptions(0x00) && !Y57::supportedOptions(0x05));
  const Y57::Calibration calibration{Y57::calibrationVersion, 0x141E, modeX, -1, 0, {}};
  assert(Y57::calibrationMatches(calibration, 0x141E, modeX, false));
  assert(!Y57::calibrationMatches(calibration, 0x141E, modeX, true));
  assert(!Y57::calibrationMatches(calibration, 0x141E, modeX | 0x10, false));
  assert(!Y57::calibrationMatches(calibration, 0x141E, modeEmm, false));
  assert(!Y57::calibrationMatches(calibration, 0x131E, modeX, false));
  const Y57::Calibration uncalibrated{0, 0, 0, 0, 0, {}};
  assert(!Y57::calibrationMatches(uncalibrated, 0x141E, modeX, false));
}

int main() {
  verifyReportedWaveforms();
  verifyY57Frames();
  verifyY57Position();
  std::puts("RA waveform replay, Y57 protocol, signed multi-turn and calibration tests passed.");
}
