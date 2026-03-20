#include <unistd.h>
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"

#include <cstdlib>
#include <cstring>

#if !defined(GOVERSION) || (GOVERSION != 1 && GOVERSION != 2)
#error GOVERSION must be defined to be either 1 or 2
#endif

namespace {
constexpr int kMinMotorId = 0;
constexpr int kMaxMotorId = 14;
constexpr int kBroadcastId = 15;  // Protocol broadcast address, not a physical motor id.
constexpr int kUnknownOldId = -1;
}

static void usage(const char* argv0) {
  printf("Go Motor ID change tool.\n");
  printf("Version: %d\n\n", GOVERSION);
  printf("Motor IDs are 0..14.\n");
  printf("If current ID is unknown, use 'any' (or -1) as [id].\n");
  printf("Notice: There cannot be motors with the same ID on a RS-485 bus!!!\n\n");
  printf("usage: %s [tty device] [id] [target_id]\n", argv0);
  printf("ex:    %s /dev/ttyUSB0 0 1  :Set motor 0 to id 1 [id] [target_id]\n", argv0);
  printf("ex:    %s /dev/ttyUSB0 any 1:Set unknown-id motor to id 1 (single motor on bus)\n", argv0);
}

static bool parseOldId(const char* arg, int* outOldId) {
  if (arg == nullptr || outOldId == nullptr) {
    return false;
  }

  if (strcmp(arg, "any") == 0 || strcmp(arg, "broadcast") == 0 || strcmp(arg, "-1") == 0) {
    *outOldId = kUnknownOldId;
    return true;
  }

  const int parsed = atoi(arg);
  if (parsed < kMinMotorId || parsed > kMaxMotorId) {
    return false;
  }
  *outOldId = parsed;
  return true;
}

static bool probeMotor(SerialPort& serial, MotorType type, int id) {
  if (id < kMinMotorId || id > kMaxMotorId) {
    return false;
  }

  MotorCmd cmd;
  MotorData data;
  cmd.motorType = type;
  data.motorType = type;

  // Use FOC mode for probing because some firmwares only return full feedback in this mode.
  cmd.mode = queryMotorMode(type, MotorMode::FOC);
  cmd.id = static_cast<unsigned short>(id);
  cmd.kp = 0.0;
  cmd.kd = 0.0;
  cmd.q = 0.0;
  cmd.dq = 0.0;
  cmd.tau = 0.0;

  if (!serial.sendRecv(&cmd, &data)) {
    return false;
  }
  return data.correct && data.motor_id == static_cast<unsigned char>(id);
}

static bool sendChangeId(SerialPort& serial, int oldid, int newid, bool highNibbleIsNewId) {
  uint8_t packed = 0;
  if (highNibbleIsNewId) {
    packed = static_cast<uint8_t>(((newid & 0xF) << 4) | (oldid & 0xF));
  } else {
    packed = static_cast<uint8_t>(((oldid & 0xF) << 4) | (newid & 0xF));
  }

  uint8_t buffer[] = {0xFB, 0x01, packed, 0xBB};
  if (serial.send(buffer, sizeof(buffer)) != sizeof(buffer)) {
    return false;
  }

  // The bootloader may or may not ACK this command depending on current state.
  usleep(200);
  uint8_t recvBuf[4] = {0};
  (void)serial.recv(recvBuf, sizeof(recvBuf));
  return true;
}

static bool exitBootloader(SerialPort& serial) {
  for (int id = 0; id < 15; ++id) {
    uint8_t exitBuffer[] = {
        0xFB, 0x04, 0x00, 0xBB,
        0xFB, 0x03, 0x00, 0xBB,
    };
    exitBuffer[2] = static_cast<uint8_t>(id);
    exitBuffer[6] = static_cast<uint8_t>(id);

    if (serial.send(&exitBuffer[0], 4) != 4) {
      return false;
    }
    usleep(200);

    if (serial.send(&exitBuffer[4], 4) != 4) {
      return false;
    }
    usleep(500);
  }
  return true;
}

int main(int argc, const char* argv[]) {
  if (argc < 4) {
    usage(argv[0]);
    return 0;
  }

  const char* serialPort = argv[1];
  int oldid = kUnknownOldId;
  if (!parseOldId(argv[2], &oldid)) {
    fprintf(stderr, "Invalid old id '%s', expected 0..14 or any/-1\n", argv[2]);
    return 1;
  }
  const int newid = atoi(argv[3]);

  if (newid < kMinMotorId || newid > kMaxMotorId) {
    fprintf(stderr, "Invalid target id %d, expected 0..14\n", newid);
    return 1;
  }
  if (oldid != kUnknownOldId && oldid == newid) {
    fprintf(stderr, "Old id and target id are the same (%d), nothing to do\n", oldid);
    return 1;
  }

  SerialPort serial(serialPort);
  MotorCmd cmd;
  MotorData data;

#if GOVERSION == 1
  cmd.motorType = MotorType::GO_M8010_6;
  data.motorType = MotorType::GO_M8010_6;
#elif GOVERSION == 2
  cmd.motorType = MotorType::GO_2;
  data.motorType = MotorType::GO_2;
#else
#error GOVERSION must be defined to be either 1 or 2
#endif

  bool oldIdRespondsBefore = false;
  if (oldid != kUnknownOldId) {
    oldIdRespondsBefore = probeMotor(serial, cmd.motorType, oldid);
    if (!oldIdRespondsBefore) {
      fprintf(stderr,
              "Motor id %d did not respond before change. Continuing with fallback search.\n",
              oldid);
    }
  }

  bool changed = false;
  const bool nibbleOrders[] = {true, false};
  const unsigned short entryIdsPreferred[] = {
      static_cast<unsigned short>((oldid == kUnknownOldId ? kBroadcastId : oldid) & 0xF),
      static_cast<unsigned short>(kBroadcastId),
  };
  const unsigned short entryIdsFallback[] = {
      static_cast<unsigned short>(kBroadcastId),
      static_cast<unsigned short>((oldid == kUnknownOldId ? kBroadcastId : oldid) & 0xF),
  };
  const unsigned short* entryIds = oldIdRespondsBefore ? entryIdsPreferred : entryIdsFallback;

  const int oldIdCandidates[] = {
      (oldid == kUnknownOldId ? kBroadcastId : oldid),
      kBroadcastId,
  };

  for (bool highNibbleIsNewId : nibbleOrders) {
    for (int candidate = 0; candidate < 2; ++candidate) {
      const int changeOldId = oldIdCandidates[candidate];
      for (int i = 0; i < 2; ++i) {
        const unsigned short entryId = entryIds[i];
        // Enter boot loader. Try specific entry first, then broadcast fallback.
        cmd.mode = 7;
        cmd.id = entryId;
        cmd.kp = 0.0;
        cmd.kd = 0.0;
        cmd.q = 0.0;
        cmd.dq = 0.0;
        cmd.tau = 0.0;
        (void)serial.sendRecv(&cmd, &data);
        usleep(200000);

        if (!sendChangeId(serial, changeOldId, newid, highNibbleIsNewId)) {
          fprintf(stderr, "Failed to send changeid command\n");
          return 1;
        }

        usleep(200000);
        if (!exitBootloader(serial)) {
          fprintf(stderr, "Failed to send swmotor command\n");
          return 1;
        }

        usleep(300000);
        const bool newResponds = probeMotor(serial, cmd.motorType, newid);
        const bool oldResponds = (oldid >= kMinMotorId && oldid <= kMaxMotorId)
                                     ? probeMotor(serial, cmd.motorType, oldid)
                                     : false;

        if (newResponds && (oldid == kUnknownOldId || !oldResponds)) {
          changed = true;
          break;
        }
      }
      if (changed) {
        break;
      }
    }
    if (changed) {
      break;
    }
  }

  if (!changed) {
    fprintf(stderr, "Failed: motor did not switch to id %d\n", newid);
    fprintf(stderr, "If old id is unknown, use 'any' and keep only one motor on the bus.\n");
    return 1;
  }

  printf("SUCCESS\n");
  return 0;
}
