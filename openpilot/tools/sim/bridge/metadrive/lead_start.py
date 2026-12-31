"""Scripted traffic with Bullet collision bodies and camera-based perception."""
import math
from pathlib import Path

from metadrive.component.vehicle.vehicle_type import MVehicle
from metadrive.constants import CollisionGroup, MetaDriveType
from panda3d.bullet import BulletBoxShape, BulletRigidBodyNode
from panda3d.core import CardMaker, Vec3

from openpilot.tools.sim.bridge.metadrive.scenarios import traffic


class LeadStart:
  def __init__(self, env, scenario="follow"):
    # Anchor to the road once, independently of subsequent ego motion.
    self.anchor = env.vehicle.origin.attachNewNode("lead-start")
    self.anchor.wrtReparentTo(env.engine.render)
    self.anchor.setZ(0)  # The ego origin is above the flat road.
    self.scenario = scenario
    self.frame = 0
    self.world = env.engine.physics_world.dynamic_world
    self.ego = env.vehicle.chassis.node()
    self.contacts = set()
    self.impacts = 0
    self.max_depth = 0.
    self.actors = [Sedan(env, self.anchor, pose.distance) for pose in traffic(scenario, 0)]
    nav = env.vehicle.navigation
    lanes = nav.current_ref_lanes
    lane_index = env.vehicle.lane_index[2]
    # These two-lane maps start along world +X. Local right points toward -Y.
    self.adjacent = float(lanes[lane_index].start[1] - lanes[1 - lane_index].start[1])
    self.route = []
    if scenario == "s-curve":
      nodes = nav.checkpoints
      self.route = [nav.map.road_network.graph[a][b][lane_index] for a, b in zip(nodes, nodes[1:])]
      self.origin = self.route[0].local_coordinates(env.vehicle.position)[0]
    self.update(False)
    for actor in self.actors:
      self.world.attachRigidBody(actor.collider.node())
    self.actor_ids = {actor.collider.node(): i for i, actor in enumerate(self.actors)}

  def close(self):
    for actor in self.actors:
      self.world.removeRigidBody(actor.collider.node())
      actor.collider.removeNode()
    self.anchor.removeNode()

  def check_contacts(self):
    touching = set()
    for manifold in self.world.getManifolds():
      a, b = manifold.getNode0(), manifold.getNode1()
      if self.ego not in (a, b):
        continue
      other = b if a == self.ego else a
      index = self.actor_ids.get(other)
      if index is None:
        continue
      # Bullet retains separated points in a manifold for several steps.
      points = [p for p in manifold.getManifoldPoints() if p.getDistance() <= 0 or p.getAppliedImpulse() > 0]
      if not points:
        continue
      self.max_depth = max(self.max_depth, -min(p.getDistance() for p in points))
      if index not in self.contacts and index not in touching:
        self.impacts += 1
        impulse = sum(p.getAppliedImpulse() for p in points)
        print(f"Collision: t={self.frame * 0.05:.2f}s actor={index} impulse={impulse:.1f}Ns", flush=True)
      touching.add(index)
    self.contacts = touching
    if self.frame and self.frame % 20 == 0:
      print(f"Physics: contacts={len(touching)} impacts={self.impacts} max_depth={self.max_depth:.4f}m", flush=True)

  def update(self, engaged):
    if engaged:
      self.frame += 1
    elapsed = self.frame * 0.05
    for i, (actor, pose) in enumerate(zip(self.actors, traffic(self.scenario, elapsed, self.adjacent))):
      actor.move(pose)
      if self.route:
        s = self.origin + pose.distance
        for lane in self.route:
          if s <= lane.length:
            break
          s -= lane.length
        x, y = lane.position(s, 0)
        actor.car.setPos(self.anchor.getParent(), float(x), float(y), 0)
        actor.car.setH(self.anchor.getParent(), math.degrees(lane.heading_theta_at(s)) - 90)
      actor.sync_collider()
      if engaged and self.frame % 20 == 0:
        print(f"Traffic[{i}] t={elapsed:.0f}s position={pose.distance:.1f}m speed={pose.speed:.1f}m/s "
              f"offset={pose.offset:.1f}m braking={pose.braking}", flush=True)


class Sedan:
  def __init__(self, env, anchor, start):
    self.car = anchor.attachNewNode("lead")
    self.start = start
    # MetaDrive 0.4.2.3 MVehicle, bundled separately from the minimal simulator assets.
    assets = Path(__file__).resolve().parent / "assets" / "130"
    body = env.engine.loader.loadModel(str(assets / "vehicle.gltf"))
    body.reparentTo(self.car)
    # Keep the rear bumper at the original lead trajectory, independent of mesh origin.
    lower, upper = body.getTightBounds()
    center_y = -lower.y - MVehicle.path[2][1]
    body.setPos(0, -lower.y, MVehicle.path[2][2])
    # The visual origin is at the rear bumper. Place the solid hull at the mesh centre.
    half = (upper - lower) * 0.5
    self.center = Vec3(0, half.y, half.z + lower.z + body.getZ())
    node = BulletRigidBodyNode(MetaDriveType.VEHICLE)
    node.addShape(BulletBoxShape(half))
    node.setKinematic(True)
    node.setDeactivationEnabled(False)
    node.setIntoCollideMask(CollisionGroup.Vehicle)
    self.collider = env.engine.render.attachNewNode(node)
    self.wheels = []
    for axle, name in ((MVehicle.FRONT_WHEELBASE, "front"), (-MVehicle.REAR_WHEELBASE, "back")):
      tire = env.engine.loader.loadModel(str(assets / f"right_tire_{name}.gltf"))
      radius = -tire.getTightBounds()[0].z
      for side in (-1, 1):
        wheel = tire.copyTo(self.car)
        wheel.setScale(side, 1, 1)
        wheel.setTwoSided(True)
        wheel.setPos(side * MVehicle.LATERAL_TIRE_TO_CENTER, center_y + axle, radius)
        self.wheels.append((wheel, radius))
    self.lights = []
    for side in (-1, 1):
      lamp = CardMaker("brake-light")
      lamp.setFrame(-0.17, 0.17, -0.028, 0.028)
      light = self.car.attachNewNode(lamp.generate())
      light.setPos(side * 0.52, 0.045, 0.80)
      light.setShaderOff(100)
      light.setLightOff()
      light.setColor(1, 0.025, 0.01, 1)
      self.lights.append(light)

  def sync_collider(self):
    root = self.collider.getParent()
    self.collider.setPosQuat(root.getRelativePoint(self.car, self.center), self.car.getQuat(root))

  def move(self, pose):
    self.car.setPos(pose.offset, pose.distance, 0)
    self.car.setH(pose.yaw)
    for wheel, radius in self.wheels:
      wheel.setP(-math.degrees((pose.distance - self.start) / radius))
    for light in self.lights:
      if pose.braking:
        light.show()
      else:
        light.hide()
