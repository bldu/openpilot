"""Camera-only lead on the straight at the start of the MetaDrive track."""
from panda3d.core import CardMaker


class LeadStart:
  def __init__(self, env):
    # Anchor to the road once, independently of subsequent ego motion.
    self.anchor = env.vehicle.origin.attachNewNode("lead-start")
    self.anchor.wrtReparentTo(env.engine.render)
    self.car = self.anchor.attachNewNode("lead")
    self.car.setShaderOff(100)
    self.car.setLightOff()
    self.car.setTwoSided(True)
    self.frame = 0

    def panel(x, z, w, h, color, depth=0.0):
      card = CardMaker("panel")
      card.setFrame(x-w/2, x+w/2, z-h/2, z+h/2)
      node = self.car.attachNewNode(card.generate())
      node.setY(depth)
      node.setColor(*color, 1)
      return node

    dark = (0.025, 0.03, 0.04)
    paint = (0.48, 0.53, 0.58)
    panel(0, 0.14, 1.66, 0.26, dark, 0.1)
    panel(0, 0.68, 1.84, 0.88, paint)
    panel(0, 1.27, 1.58, 0.51, paint, 0.35)
    panel(0, 1.29, 1.49, 0.39, (0.065, 0.09, 0.12), 0.32)
    panel(0, 1.51, 1.54, 0.05, (0.76, 0.8, 0.85), 0.29)
    panel(0, 0.33, 1.8, 0.17, dark, -0.02)
    panel(0, 0.49, 1.82, 0.06, (0.31, 0.35, 0.4), -0.03)
    panel(0, 0.69, 0.54, 0.22, dark, -0.02)
    panel(0, 0.69, 0.46, 0.16, (0.85, 0.85, 0.8), -0.03)
    panel(0, 0.92, 0.13, 0.08, dark, -0.02)
    self.lights = [panel(0, 1.45, 0.36, 0.04, dark, 0.3)]
    for side in (-1, 1):
      panel(side*0.75, 0.19, 0.25, 0.38, dark, 0.05)
      panel(side*0.95, 1.07, 0.2, 0.1, dark, 1.6)
      panel(side*0.69, 0.9, 0.44, 0.2, (0.22, 0.01, 0.01), -0.02)
      self.lights.append(panel(side*0.69, 0.94, 0.39, 0.09, dark, -0.04))
      panel(side*0.68, 0.84, 0.25, 0.04, paint, -0.04)
    self.update(False)

  def update(self, engaged):
    if engaged:
      self.frame += 1
    # Hold for 3 s after engagement, then accelerate at 1.5 m/s² to 6 m/s.
    t = max(0., self.frame * 0.05 - 3.)
    # Cruise for 3 s and brake symmetrically to rest on the same straight.
    if t < 4.:
      distance, speed = 8. + 0.75 * t**2, 1.5 * t
    elif t < 7.:
      distance, speed = 20. + 6. * (t - 4.), 6.
    else:
      remaining = max(11. - t, 0.)
      distance, speed = 50. - 0.75 * remaining**2, 1.5 * remaining
    self.car.setY(distance)
    for light in self.lights:
      light.setColor(1.0 if t == 0 or t >= 7. else 0.22, 0.01, 0.01, 1)
    if engaged and self.frame % 20 == 0:
      print(f"Lead: t={self.frame / 20:.0f}s position={distance:.1f}m speed={speed:.1f}m/s", flush=True)
