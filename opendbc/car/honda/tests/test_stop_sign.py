import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.honda.hondacan import honda_checksum
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, DBC

CAMERA_MESSAGES = 0x35E

# from comma's public recording of an 11th gen Accord, f39cf149898833ff/0000002b--54f3fae045
ACCORD_MESSAGES = {
  "nothing": (bytes.fromhex("0a007d0002000486"), False, 0),
  "25 mph": (bytes.fromhex("0a006500020004ad"), False, 25),
  "55 mph": (bytes.fromhex("0a006b0002000489"), False, 55),
  "stop sign": (bytes.fromhex("0a007900020004a8"), True, 0),
}


class TestStopSign(unittest.TestCase):
  def setup_car(self, candidate, camera_messages=True):
    fingerprint = {bus: {} for bus in range(8)}
    if camera_messages:
      fingerprint[0][CAMERA_MESSAGES] = 8
    CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=True, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
    self.CI = CarInterface(CP, CP_SP)
    self.frame = 0

  def receive(self, dat, bus=2) -> structs.CarStateSP:
    """Sends it for a second, with a running counter like the car does"""
    for _ in range(10):
      self.frame += 1
      dat = bytearray(dat)
      dat[7] = (dat[7] & 0xC0) | (self.frame % 4) << 4
      dat[7] |= honda_checksum(CAMERA_MESSAGES, None, dat)
      ret = self.CI.update([(self.frame * 100_000_000, [(CAMERA_MESSAGES, bytes(dat), bus)])])[1]
    return ret

  def test_accord_messages(self):
    self.setup_car(CAR.HONDA_ACCORD_11G)
    for _ in range(3):
      for name, (dat, stop_sign, speed_limit) in ACCORD_MESSAGES.items():
        with self.subTest(name):
          ret = self.receive(dat)
          self.assertIs(ret.stopSign, stop_sign)
          self.assertAlmostEqual(ret.speedLimit * 2.23694, speed_limit, places=2)

  def test_civic_reports_it_next_to_the_speed_limit(self):
    self.setup_car(CAR.HONDA_CIVIC_2022)
    packer = CANPacker(DBC[CAR.HONDA_CIVIC_2022][Bus.pt])
    for road_sign, stop_sign in ((0, False), (89, True), (88, False), (0, False)):
      _, dat, bus = packer.make_can_msg("CAMERA_MESSAGES", 2, {"SPEED_LIMIT_SIGN": 103, "ROAD_SIGN": road_sign})
      ret = self.receive(dat, bus)
      self.assertIs(ret.stopSign, stop_sign)
      self.assertAlmostEqual(ret.speedLimit * 2.23694, 35, places=2)

  def test_only_from_the_camera(self):
    self.setup_car(CAR.HONDA_ACCORD_11G)
    self.assertFalse(self.receive(ACCORD_MESSAGES["stop sign"][0], bus=0).stopSign)

  def test_car_without_camera_messages(self):
    self.setup_car(CAR.HONDA_ACCORD_11G, camera_messages=False)
    self.assertFalse(self.receive(ACCORD_MESSAGES["stop sign"][0]).stopSign)


if __name__ == "__main__":
  unittest.main()
