"""Visual traffic trajectories in seconds, metres and metres per second."""
import math
from typing import NamedTuple


class Pose(NamedTuple):
  distance: float
  speed: float
  braking: bool
  offset: float = 0.
  yaw: float = 0.


def drive(t, start, segments):
  # Each segment specifies duration and final speed under constant acceleration.
  distance, speed = start, 0.
  for duration, target in segments:
    acceleration = (target - speed) / duration
    dt = min(t, duration)
    distance += speed * dt + 0.5 * acceleration * dt**2
    if t < duration:
      return Pose(distance, speed + acceleration * dt, target == 0)
    speed = target
    t -= duration
  return Pose(distance, speed, True)


def change_lane(pose, t, start, end, width):
  # Cosine interpolation keeps lateral speed continuous at both ends.
  duration = 3.
  phase = math.pi * min(1., max(0., t / duration))
  offset = width * (start + (end - start) * (1 - math.cos(phase)) / 2)
  lateral = width * (end - start) * math.pi * math.sin(phase) / (2 * duration)
  return pose._replace(offset=offset, yaw=-math.degrees(math.atan2(lateral, max(0.1, pose.speed))))


def traffic(scenario, elapsed, adjacent=4.5):
  t = max(0., elapsed - 3.)
  hold = elapsed <= 3.
  if scenario == "cut-in":
    # A departing lead creates room for a slower neighbour to merge ahead.
    lead = drive(t, 8., [(4., 10.), (5., 10.), (5., 0.)])
    other = drive(t, 4., [(3., 7.), (6., 7.), (5., 0.)])
    cars = [lead, change_lane(other, t - 3., 1, 0, adjacent)]
  elif scenario == "cut-out":
    lead = drive(t, 8., [(4., 6.), (6., 6.), (4., 0.)])
    cars = [change_lane(lead, t - 4., 0, 1, adjacent), Pose(52., 0., True)]
  else:
    profiles = {
      "follow": [(4., 6.), (3., 6.), (4., 0.)],
      "emergency-brake": [(4., 6.), (3., 6.), (1., 0.)],
      "stop-go": [(3., 4.), (3., 4.), (5., 0.), (3., 0.)] * 3,
      "s-curve": [(4., 7.), (16., 7.), (4., 0.)],
    }
    cars = [drive(t, 8., profiles[scenario])]
  return [car._replace(braking=True) for car in cars] if hold else cars
