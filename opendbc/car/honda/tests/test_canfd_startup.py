import unittest
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, DBC
from opendbc.safety.tests.libsafety import libsafety_py

SafetyModel = structs.CarParams.SafetyModel

ACC_CONTROL = 0x1DF
RADAR_MESSAGES = (ACC_CONTROL, 0x1EF, 0x30C, 0x39F)  # and ACC_CONTROL_ON, ACC_HUD, RADAR_HUD
RADAR_REQUEST, RADAR_RESPONSE = 0x18DAB0F1, 0x18DAF1B0

# in mvl-boston's logs the brake module was fine after 100 ms without ACC_CONTROL, and faulted after 113 ms
BRAKE_FAULT_TIME = 0.11


class Startup:
  """Starts a CAN FD Honda in 10 ms steps. The car code and the panda safety code are real, the rest of the car is simulated"""

  def __init__(self, alpha_long=True, ready_time=3.0, safety_delay=0.1, lost_requests=0, camera=True, candidate=CAR.HONDA_ACCORD_11G):
    fingerprint = {bus: {} for bus in range(8)}
    fingerprint[0][0x1BE] = 3  # BRAKE_MODULE
    self.CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=alpha_long, is_release=False, docs=False)
    self.CP_SP = CarInterface.get_params_sp(self.CP, candidate, fingerprint, [], alpha_long=alpha_long, is_release_sp=False, docs=False)
    assert self.CP.openpilotLongitudinalControl == alpha_long
    self.CI = CarInterface(self.CP, self.CP_SP)
    self.packer = CANPacker(DBC[candidate][Bus.pt])

    self.t = 0.0
    self.frame = 0
    self.sendcan = []
    self.cruise_fault_shown = False
    self.cruise_available = False
    self.cruise_became_unavailable = False

    # openpilot: controls are ready at ready_time, and pandad switches the panda to the car's safety mode safety_delay later
    self.ready_time, self.safety_delay = ready_time, safety_delay
    self.initialized = False
    self.relay_open_time = None
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(SafetyModel.elm327, 1)
    self.safety.init_tests()

    self.camera = camera
    self.radar_alive = True
    self.radar_session = False
    self.radar_request_time = 0.0
    self.radar_silenced_times = []
    self.lost_requests = lost_requests
    self.radar_codes_cleared = False
    self.other_ecu_requests = 0

    self.brake_fault = False
    self.last_acc_control = 0.0
    self.longest_gap = 0.0
    self.openpilot_acc_controls = 0
    self.overlaps = 0

  def radar_receives(self, dat):
    if self.lost_requests > 0 and dat[1] in (0x10, 0x28) and self.relay_open_time is not None:
      self.lost_requests -= 1
      return []
    self.radar_request_time = self.t
    if dat[1:3] == b"\x10\x03":
      self.radar_session = True
      return [CanData(RADAR_RESPONSE, b"\x06\x50\x03\x00\x32\x01\xf4\x00", 0)]
    elif dat[1:5] == b"\x14\xff\xff\xff" and self.radar_session:
      self.radar_codes_cleared = True
      return [CanData(RADAR_RESPONSE, b"\x01\x54\x00\x00\x00\x00\x00\x00", 0)]
    elif dat[1:4] == b"\x28\x83\x03" and self.radar_session and self.radar_alive:
      self.radar_alive = False
      self.radar_silenced_times.append(self.t)
    return []

  def step_car(self):
    self.t += 0.01
    self.frame += 1
    if self.initialized and self.relay_open_time is None and self.t >= self.init_time + self.safety_delay - 1e-6:
      config = self.CP.safetyConfigs[-1]
      self.safety.set_safety_hooks(getattr(config.safetyModel, "raw", config.safetyModel), int(config.safetyParam))
      self.safety.init_tests()
      self.relay_open_time = self.t

    # what openpilot sent, as far as the panda lets it through
    can = []
    sent = self.sendcan.copy()
    self.sendcan.clear()
    for addr, dat, bus in sent:
      if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, bytes(dat))):
        continue
      if addr == RADAR_REQUEST:
        can += self.radar_receives(bytes(dat))
      elif addr > 0x7FF:
        self.other_ecu_requests += 1
      elif addr in RADAR_MESSAGES:
        self.overlaps += self.radar_alive
        if addr == ACC_CONTROL:
          self.openpilot_acc_controls += 1
          self.last_acc_control = self.t

    # the radar starts talking again 5 s after the last tester present
    if self.radar_session and self.t - self.radar_request_time > 5.0:
      self.radar_session, self.radar_alive = False, True
    # every 20 ms, but 10 ms late now and then
    if self.radar_alive and (self.frame % 50 == 1 or (self.frame % 2 == 0 and self.frame % 50 != 0)):
      can.append(self.packer.make_can_msg("ACC_CONTROL", 0, {}))
      self.last_acc_control = self.t
    if self.camera and self.relay_open_time is None:
      can.append(self.packer.make_can_msg("STEERING_CONTROL", 0, {}))

    gap = self.t - self.last_acc_control
    self.longest_gap = max(self.longest_gap, gap)
    self.brake_fault |= gap > BRAKE_FAULT_TIME
    if self.frame % 2 == 0:
      can.append(self.packer.make_can_msg("BRAKE_MODULE", 0, {"CRUISE_FAULT": self.brake_fault}))
    if self.frame % 10 == 0:
      can.append(self.packer.make_can_msg("SCM_FEEDBACK", 0, {"MAIN_ON": 1}))

    for addr, dat, bus in can:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, bytes(dat)))
    return [CanData(*msg) for msg in can]

  def run(self, seconds):
    CC, CC_SP = structs.CarControl().as_reader(), structs.CarControlSP()
    for _ in range(round(seconds / 0.01)):
      CS, _ = self.CI.update([(int(self.t * 1e9), self.step_car())])
      self.cruise_fault_shown |= CS.accFaulted
      self.cruise_became_unavailable |= self.cruise_available and not CS.cruiseState.available
      self.cruise_available = CS.cruiseState.available
      if self.t >= self.ready_time:
        if not self.initialized:
          with patch("opendbc.car.isotp_parallel_query.time.monotonic", lambda: self.t):
            self.CI.init(self.CP, self.CP_SP, lambda wait_for_one=False: [self.step_car()] if wait_for_one else [], self.sendcan.extend)
          self.initialized, self.init_time = True, self.t
        self.sendcan.extend(self.CI.apply(CC, CC_SP, int(self.t * 1e9))[1])
    return self


class TestCanFdStartup(unittest.TestCase):
  def assert_took_over(self, car):
    self.assertFalse(car.brake_fault, f"brake module went {car.longest_gap:.2f} s without ACC_CONTROL")
    self.assertFalse(car.radar_alive)
    self.assertGreater(car.openpilot_acc_controls, 0)
    self.assertEqual(car.overlaps, 0, "sent the radar's messages while it still did")
    self.assertFalse(car.safety.get_relay_malfunction())
    self.assertFalse(car.cruise_fault_shown)
    # MADS can turn on steering when cruise becomes available, so that must not go off and on during the takeover
    self.assertTrue(car.cruise_available)
    self.assertFalse(car.cruise_became_unavailable)

  def test_takeover_without_brake_fault(self):
    # pandad checks for the switch every 100 ms, and it took up to 234 ms in mvl-boston's logs
    for safety_delay in (0.0, 0.05, 0.1, 0.12, 0.15, 0.25, 0.5):
      with self.subTest(safety_delay=safety_delay):
        car = Startup(safety_delay=safety_delay).run(15.0)
        self.assert_took_over(car)
        self.assertLess(car.longest_gap, 0.08)
        self.assertEqual(len(car.radar_silenced_times), 1)
        self.assertTrue(car.radar_codes_cleared)
        self.assertEqual(car.other_ecu_requests, 0)  # no other computer's stored codes get erased

  def test_radar_left_alone_until_relay_opens(self):
    # openpilot can take a while to be ready
    for ready_time in (0.5, 3.0, 8.0):
      with self.subTest(ready_time=ready_time):
        car = Startup(ready_time=ready_time, safety_delay=0.3).run(ready_time + 5.0)
        self.assert_took_over(car)
        self.assertGreater(car.radar_silenced_times[0], car.relay_open_time)
        self.assertLess(car.radar_silenced_times[0], car.relay_open_time + 0.2)

  def test_takeover_without_camera(self):
    self.assert_took_over(Startup(camera=False, safety_delay=0.3).run(8.0))

  def test_lost_requests_are_retried(self):
    for lost_requests in (1, 2, 3, 4):
      with self.subTest(lost_requests=lost_requests):
        self.assert_took_over(Startup(lost_requests=lost_requests).run(8.0))

  def test_radar_that_will_not_go_silent(self):
    # openpilot must not pretend to be in control. The car keeps its own cruise control and emergency braking
    car = Startup(lost_requests=1000).run(4.5)
    self.assertFalse(car.cruise_fault_shown)
    car.run(10.0)
    self.assertTrue(car.cruise_fault_shown)
    self.assertTrue(car.radar_alive)
    self.assertFalse(car.brake_fault)
    self.assertEqual(car.openpilot_acc_controls, 0)

  def test_radar_waking_up_is_silenced_again(self):
    car = Startup().run(8.0)
    car.radar_session, car.radar_alive = False, True
    car.run(0.3)
    self.assertEqual(len(car.radar_silenced_times), 2)
    self.assertLessEqual(car.overlaps, len(RADAR_MESSAGES))  # these are already on their way when the radar is first heard again
    car.overlaps = 0
    self.assert_took_over(car)

  def test_radar_that_stays_awake_during_a_drive(self):
    car = Startup().run(8.0)
    self.assert_took_over(car)
    car.radar_session, car.radar_alive, car.lost_requests = False, True, 1000
    self.assertFalse(car.run(1.5).cruise_fault_shown)
    self.assertTrue(car.run(1.0).cruise_fault_shown)

  def test_stock_cruise_keeps_the_radar(self):
    car = Startup(alpha_long=False).run(10.0)
    self.assertTrue(car.radar_alive)
    self.assertFalse(car.radar_session)
    self.assertFalse(car.cruise_fault_shown)
    self.assertTrue(car.cruise_available)
    self.assertEqual(car.openpilot_acc_controls, 0)


if __name__ == "__main__":
  unittest.main()
