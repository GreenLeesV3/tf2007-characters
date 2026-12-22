//! Vehicle bodies in the rigid-body world (VEH-1; physics-contacts.md §8.1, the oracles
//! research/notes/native_vehicle_prop_suite.py and native_vehicle_car_suite.py). Natively the car body is an ordinary
//! engine box (type 4, flags 0x07, group 2, material car+0x220) in the same world as the props and the other cars:
//! when it starts to overlap a prop or another car the overlap events make a dynamic pair (box-box, or box-list for
//! a compound car) and the islands merge, and the merged island steps every body in one PGS.
//!
//! The port keeps the car's own island step (tf_core::car, bit-identical with the oracle) and adds the car
//! to the world as a *mirror* body: the world uses it for the broadphase, pairs and islands, and calls
//! back into the vehicle ([`VehicleHooks`]) for the parts of the island step that belong to the car:
//!
//! - alone in its island (no dynamic pair): the vehicle's own island step ([`VehicleHooks::solo_step`]);
//! - in a shared island (island step 0x634c30): for every body in island body order, a car's force callback,
//!   gravity and velocity integration; the contact builds in pair order (a car's static pair from its cached
//!   triangle list, 0x622c50(1)); the island constraint list (every car's parking joints, in list order) before the
//!   pairs' joints; one PGS for every body of the island; then per body in island order a car's v += dv and
//!   position integration (its proxy moves there). [EMU] The island pair order after a merge is (new pair, A's
//!   list, B's list); a split rebuild reverses it.
//!
//! The island constraint list ([`super::island::Island::constraints`]) holds (car, wheel): a car's registration
//! prepends (wheel N-1 first), a merge appends the other island's list, and a split rebuild re-adds every entry at
//! the head of its car's new island, so a shared island's list of both cars reverses as a whole ("VEH-1 car vs
//! car oracle" §3, case optimus_rear_end_bb frame 273). Each car gets its own wheels of that list in list order
//! ([`VehicleHooks::set_parking_order`] for its solo step, [`VehicleHooks::constraint_rows`] in a shared one).
//!
//! The scene step of the vehicles is [`World::step_vehicles`]: every given car's island is stepped in world island
//! list order (newest first) with the hooks of every given car in it. The other islands are stepped by
//! [`World::step`], which skips islands holding a vehicle. Islands do not interact inside a step (§5.3b), so only
//! the order of callbacks differs from one scene step [INFERRED]; and the order of the broadphase proxy moves
//! ([`super::broadphase`]): the vehicles' islands move their proxies before the other islands', natively their
//! order is the world island list's. It decides the event order (shape A of a same-type pair) only when bodies of
//! two islands move into or out of contact in the same step.
//! An island with the half-step flag (a thrown prop in it, or the player's car with shape flag 0x08 once a pair or a
//! rebuild re-evaluated the flag; also a car alone in it) runs two half steps, each followed by the time-of-impact
//! pass, whose move the car takes back ([`VehicleHooks::adopt`]) [EMU: native-vehicle-prop-player.json 5/5].
//! [OPEN] (counted): a vehicle in a shared island whose hooks were not given is stepped as an ordinary box without
//! its car parts ([`VehicleStats::other_vehicles`]).

use super::body::{Body, phys_flags};
use super::host::{ContactListener, StaticGeometry};
use super::island::{Island, PairRef};
use super::material::{Material, MaterialId};
use super::math::*;
use super::shape::{BoxShape, flags as shape_flags};
use super::solver::{Row, joint_rows, solve};
use super::world::{BodyId, MAX_STEP, MAX_STEPS, World};

/// Car body collision group (0x655eb0 -> shape vtable +0xc (2)).
pub const VEHICLE_GROUP: u8 = 2;

/// The vehicle body's rigid state as the world mirrors it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleState {
    pub com: V3,
    pub quat: [f32; 4],
    pub v: V3,
    pub w: V3,
    pub com_offset: V3,
    pub matrix: M4,
    pub mass: f32,
    pub inv_mass: f32,
    pub inv_inertia: V3,
    pub half_extents: V3,
    /// Car material slot 0 (car+0x220: 0.25 upright, 2.0 upside down, 1.0 at the flip).
    pub friction: f32,
    /// Extra boxes of a compound body (Optimus, G1 Optimus, Shilka: car::compound_boxes, local matrix and half
    /// extents); empty for a single box.
    pub extra_boxes: &'static [(M4, V3)],
    /// Parking joints (one per wheel), registered in the island constraint list when the vehicle is added.
    pub wheels: usize,
    /// Shape flag 0x08 of the player's car (car::Car::continuous_shape): the body box gets flags 0x0f, a shape list's
    /// header 0x0e (its child boxes keep 0x07). It widens the broadphase box by 0.1 v and makes every pair of the car
    /// continuous, so an island rebuilt around the car gets the half-step flag (two half steps, each with the
    /// time-of-impact pass) [EMU: native-vehicle-prop-player.json].
    pub continuous_shape: bool,
}

/// The vehicle's parts of the island step (see the module doc).
pub trait VehicleHooks {
    fn state(&self) -> VehicleState;
    /// The vehicle alone in its island: its own island step of `h`.
    fn solo_step(&mut self, h: f32);
    /// Shared island: force callback, gravity, velocity integration; returns the world inverse inertia.
    fn integrate(&mut self, h: f32) -> M4;
    /// Shared island: the contact build of the vehicle's static pair (its cached triangle list).
    fn static_build(&mut self);
    /// The vehicle's parking joints (wheel indices) in the order of its island's constraint list before this step:
    /// wheel N-1 first after the car init; each rebuild of the island by a split reverses the island's list (the
    /// split 0x621f60). Applies to the solo step.
    fn set_parking_order(&mut self, _wheels: &[usize]) {}
    /// Island constraint rows (parking joints) of the given wheels, in that order, for the vehicle at body index `me`
    /// (only the enabled joints make rows).
    fn constraint_rows(&self, me: usize, wheels: &[usize], bodies: &[Body], rows: &mut Vec<Row>);
    /// The vehicle's static-pair joint rows.
    fn static_rows(&self, me: usize, bodies: &[Body], rows: &mut Vec<Row>);
    /// Accumulated impulses back into the parking joints (`constraint`: the rows of `wheels` as
    /// [`VehicleHooks::constraint_rows`] made them) and the static-pair joints.
    fn store(&mut self, wheels: &[usize], constraint: &[Row], statics: &[Row]);
    /// v += dv, w += dw, position integration and root sync.
    fn finish(&mut self, dv: V3, dw: V3, h: f32);
    /// The time-of-impact pass moved the vehicle's body (0x634480: the matrix position moved back and forward, then
    /// the orientation and centre of mass rebuilt from the matrix): the vehicle takes the body's matrix, centre of
    /// mass and quaternion.
    fn adopt(&mut self, matrix: &M4, com: V3, quat: [f32; 4]);
    /// The game contact pass 0x50a850 on a dynamic pair holding the vehicle: s = (v_B(c) - v_A(c)) . n per
    /// point (velocities at the contact build, after the velocity integration).
    fn contact_speeds(&mut self, _speeds: &[f32]) {}
}

/// Counters of the vehicle path (never silent).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VehicleStats {
    pub solo_steps: u64,
    /// Steps of a vehicle alone in an island with the half-step flag (the shared-island path).
    pub solo_half_steps: u64,
    /// Steps of a shared island (one per island, whatever the number of cars in it).
    pub shared_steps: u64,
    /// Kept for the report format: always 0 (half-step islands run the time-of-impact pass).
    pub toi_skipped: u64,
    /// Unfrozen vehicles in a stepped shared island without hooks (stepped as an ordinary body) [OPEN].
    pub other_vehicles: u64,
    /// Pairs made between two vehicle bodies (car vs car).
    pub vehicle_pairs: u64,
    /// Shared island steps holding two or more cars with hooks.
    pub multi_vehicle_steps: u64,
}

/// One row of the parking constraint (0x642630 for a ContactJoint whose A is the car and B the static
/// world): J = n, -t1, -t2, rA = (p + n depth) - com.
pub fn parking_rows(me: usize, com: V3, point: V3, normal: V3, depth: f32, mu: f32, lambda: [f32; 3], rows: &mut Vec<Row>) {
    let centre = [normal[0] * depth + point[0], normal[1] * depth + point[1], normal[2] * depth + point[2]];
    let ra = sub(centre, com);
    let (t1, t2) = plane_space(normal);
    let base = rows.len();
    let mk = |ja: V3, lo: f32, hi: f32, bias: f32, lambda: f32, normal: Option<usize>| Row {
        ja,
        aa: cross(ra, ja),
        jb: neg(ja),
        ab: [0.0; 3],
        mla: [0.0; 3],
        maa: [0.0; 3],
        mlb: [0.0; 3],
        mab: [0.0; 3],
        lo,
        hi,
        mu,
        bias,
        lambda,
        m: 0.0,
        rhs: 0.0,
        a: Some(me),
        b: None,
        normal,
    };
    rows.push(mk(normal, 0.0, f32::MAX, depth * 0.5, lambda[0], None));
    rows.push(mk(neg(t1), -f32::MAX, f32::MAX, 0.0, lambda[1], Some(base)));
    rows.push(mk(neg(t2), -f32::MAX, f32::MAX, 0.0, lambda[2], Some(base)));
}

/// The vehicle's static-pair joints as rows (A = the static world, B = the car).
pub fn static_joint_rows(me: usize, joints: &[super::contact::ContactJoint], bodies: &[Body], rows: &mut Vec<Row>) {
    for j in joints {
        joint_rows(j, None, Some(me), bodies, rows);
    }
}

impl World {
    /// Adds a vehicle mirror body (box, flags 0x07, group 2, its own material, no damping or spin cap,
    /// never asleep). The island step of its island belongs to [`World::step_vehicle`].
    pub fn add_vehicle(&mut self, s: &VehicleState) -> BodyId {
        let material = self.add_material(Material { friction: s.friction, ..Material::default() });
        // A compound body (0x653440) is a shape list (type 8, flags 0x06) holding the main box then each extra box;
        // the car material sits on the list only, the child boxes have none (physics-contacts.md 8.2) [Observed; EMU
        // in the car-world suite].
        let (mut shape, list) = if s.extra_boxes.is_empty() {
            (BoxShape::new(s.half_extents, shape_flags::BOX_DEFAULT, VEHICLE_GROUP, Some(material)), None)
        } else {
            let mut header = BoxShape::new([0.0; 3], 0x06, VEHICLE_GROUP, Some(material));
            header.extent = [0.0; 3];
            let mut children = vec![super::compound::Child { local: None, shape: super::compound::ChildShape::Box(BoxShape::new(s.half_extents, shape_flags::BOX_DEFAULT, VEHICLE_GROUP, None)) }];
            for (local, half) in s.extra_boxes {
                children.push(super::compound::Child { local: Some(*local), shape: super::compound::ChildShape::Box(BoxShape::new(*half, shape_flags::BOX_DEFAULT, VEHICLE_GROUP, None)) });
            }
            (header, Some(super::compound::ShapeList::new(children)))
        };
        shape.set_matrix(&s.matrix);
        let mut b = Body {
            com: s.com,
            quat: s.quat,
            v: s.v,
            w: s.w,
            com_offset: s.com_offset,
            force: [0.0; 3],
            torque: [0.0; 3],
            dv: [0.0; 3],
            dw: [0.0; 3],
            mass: s.mass,
            inv_mass: s.inv_mass,
            inv_inertia: s.inv_inertia,
            flags90: 0,
            iw: None,
            flags: phys_flags::ACTIVE | phys_flags::GRAVITY,
            sleep_count: 0,
            matrix: s.matrix,
            shape,
            list,
            entity_thrown: false,
            toi_s: 0.0,
            broadphase: ([0.0; 3], [0.0; 3]),
            island: 0,
        };
        // The box the proxy is inserted with (0x622340 adds the placed body).
        b.set_shape_matrix(&s.matrix);
        b.update_broadphase();
        // Registered before the add so that a pair the add makes with another car counts as a car-car pair.
        self.vehicles.push((self.bodies.len(), material));
        let id = self.insert_body(b);
        let k = id.0 as usize;
        // The player activation 0x444690 -> 0x653250(1) runs after the car init added the body: the bit is on the
        // shape only, so the island made by the add keeps no half-step flag until a later pair or rebuild.
        if s.continuous_shape {
            self.bodies[k].shape.flags |= shape_flags::CONTINUOUS;
        }
        let isl = self.bodies[k].island;
        // The car init registers its parking joints in wheel order, each at the head of the island constraint list
        // (0x621960): wheel N-1 first.
        for w in 0..s.wheels {
            self.islands[isl].constraints.insert(0, (k, w));
        }
        self.islands[isl].flags |= Island::AWAKE;
        id
    }

    /// Probe for the level loader's add / remove of a template body next to `id`: the removal's split rebuilds `id`'s
    /// island, which reverses its constraint list and sets the half-step flag again when one of its pairs is
    /// continuous (a player's car: its static pair) [EMU: vehicle-prop suites, compound cases].
    pub fn reverse_island_constraints(&mut self, id: BodyId) {
        let isl = self.bodies[id.0 as usize].island;
        self.islands[isl].constraints.reverse();
        if self.islands[isl].pairs.iter().any(|&p| self.pair_continuous(p)) {
            self.islands[isl].flags |= Island::HALF_STEPS;
        }
    }

    /// The vehicle's wheels in its island's constraint list order (the order of its parking rows).
    pub fn parking_list(&self, id: BodyId) -> Vec<usize> {
        let k = id.0 as usize;
        self.islands[self.bodies[k].island].constraints.iter().filter(|c| c.0 == k).map(|c| c.1).collect()
    }

    /// The live islands in world island list order (the step order: newest first).
    pub fn island_list(&self) -> Vec<&Island> {
        self.islands.iter().rev().filter(|i| i.alive).collect()
    }

    /// The dynamic pair in a slot ([`PairRef::Dyn`]).
    pub fn dyn_pair(&self, slot: usize) -> Option<&super::world::DynPair> {
        self.pairs.get(slot).and_then(Option::as_ref)
    }

    /// The vehicles sharing `id`'s island (`id` included, island body order).
    pub fn island_vehicles(&self, id: BodyId) -> Vec<BodyId> {
        let isl = &self.islands[self.bodies[id.0 as usize].island];
        isl.bodies.iter().filter(|&&b| self.is_vehicle(b)).map(|&b| BodyId(b as u32)).collect()
    }

    /// Parks a vehicle mirror while the car is not a car (robot form): out of the world, frozen and
    /// asleep (the engine has no removal; its pairs separate at the next overlap pass). The next
    /// [`World::step_vehicle`] brings it back.
    pub fn park_vehicle(&mut self, id: BodyId) {
        let k = id.0 as usize;
        let b = &mut self.bodies[k];
        b.matrix[12] = -1.0e4 - 50.0 * k as f32;
        b.matrix[13] = -1.0e4;
        b.matrix[14] = 0.0;
        b.v = [0.0; 3];
        b.w = [0.0; 3];
        b.flags |= phys_flags::FROZEN | phys_flags::ASLEEP;
        b.sync_from_matrix();
        b.update_broadphase();
        self.move_proxy(k);
    }

    pub fn vehicle_stats(&self) -> VehicleStats {
        self.vstats
    }

    pub fn is_vehicle(&self, k: usize) -> bool {
        self.vehicles.iter().any(|v| v.0 == k)
    }

    fn vehicle_material(&self, k: usize) -> Option<MaterialId> {
        self.vehicles.iter().find(|v| v.0 == k).map(|v| v.1)
    }

    /// The mirror takes the vehicle's state (exact copies).
    fn sync_mirror(&mut self, k: usize, s: &VehicleState) {
        if let Some(m) = self.vehicle_material(k) {
            self.materials[m.0 as usize].friction = s.friction;
        }
        let b = &mut self.bodies[k];
        b.com = s.com;
        b.quat = s.quat;
        b.v = s.v;
        b.w = s.w;
        b.com_offset = s.com_offset;
        b.matrix = s.matrix;
        b.mass = s.mass;
        b.inv_mass = s.inv_mass;
        b.inv_inertia = s.inv_inertia;
        b.flags &= !(phys_flags::ASLEEP | phys_flags::FROZEN);
        b.sleep_count = 0;
        b.set_shape_matrix(&s.matrix);
        b.update_broadphase();
        self.move_proxy(k);
    }

    /// [`World::step_vehicles`] for one vehicle.
    pub fn step_vehicle(&mut self, id: BodyId, dt: f32, host: &impl StaticGeometry, listener: &mut impl ContactListener, hooks: &mut impl VehicleHooks) {
        self.step_vehicles(dt, host, listener, &mut [(id, hooks as &mut dyn VehicleHooks)]);
    }

    /// The scene step 0x622b60 for the islands of the given vehicles: up to two steps of at most 1/30 s; each
    /// syncs the mirrors (in the given order), runs the overlap events, the island splits, then every island holding
    /// one of the vehicles in world island list order (newest first): alone, the vehicle's own step; shared, the
    /// island step with the hooks of every given vehicle in it (each car's proxy moves at its place in the island body
    /// order); then the overlap events again (world step 0x622ab0). Cars that share an island must be stepped by
    /// one call: a vehicle without hooks in a shared island is stepped as an ordinary box (counted).
    pub fn step_vehicles(&mut self, dt: f32, host: &impl StaticGeometry, listener: &mut impl ContactListener, cars: &mut [(BodyId, &mut dyn VehicleHooks)]) {
        let hmax = if dt < MAX_STEP { dt } else { MAX_STEP };
        if !(dt > 0.001) {
            return;
        }
        for (id, _) in cars.iter() {
            assert!(self.is_vehicle(id.0 as usize), "vehicle body");
        }
        let mut rem = dt;
        let mut i = 0;
        while i < MAX_STEPS {
            let h = if rem > hmax { hmax } else { rem };
            for (id, hooks) in cars.iter() {
                self.sync_mirror(id.0 as usize, &hooks.state());
            }
            self.vehicle_islands.clear();
            self.overlap_pass();
            self.split_islands();
            let mut order: Vec<usize> = cars.iter().map(|(id, _)| self.bodies[id.0 as usize].island).collect();
            order.sort_unstable_by(|a, b| b.cmp(a));
            order.dedup();
            for isl in order {
                self.step_hooked_island(isl, h, host, listener, cars);
            }
            self.overlap_pass();
            rem = rem - h;
            i += 1;
            if !(rem > 0.001) {
                break;
            }
        }
    }

    /// One island holding at least one of the given vehicles (forced awake): alone, the vehicle's own step; shared,
    /// [`World::vehicle_island_step`]. Returns whether it was a solo step.
    fn step_hooked_island(&mut self, isl: usize, h: f32, host: &impl StaticGeometry, listener: &mut impl ContactListener, cars: &mut [(BodyId, &mut dyn VehicleHooks)]) -> bool {
        self.islands[isl].flags |= Island::AWAKE;
        self.vehicle_islands.push(isl);
        for (id, hooks) in cars.iter_mut() {
            if self.bodies[id.0 as usize].island == isl {
                hooks.set_parking_order(&self.parking_list(*id));
            }
        }
        if self.islands[isl].bodies.len() == 1 && self.islands[isl].flags & Island::HALF_STEPS == 0 {
            let k = self.islands[isl].bodies[0];
            let (_, hooks) = cars.iter_mut().find(|(id, _)| id.0 as usize == k).expect("vehicle hooks");
            self.vstats.solo_steps += 1;
            hooks.solo_step(h);
            let s = hooks.state();
            self.sync_mirror(k, &s);
            true
        } else {
            if self.islands[isl].bodies.len() == 1 {
                self.vstats.solo_half_steps += 1;
            } else {
                self.vstats.shared_steps += 1;
            }
            if self.islands[isl].flags & Island::HALF_STEPS != 0 {
                // A thrown body in the island, or the player's car (flag 0x08) once a split rebuilt its island (flag
                // 4): two half steps, each the island step 0x634c30 with its time-of-impact passes, as for any other
                // island (EMU: vehicle-prop suite bb_thrown_barrier, player_*). A car alone in such an island takes
                // this path too (its own step has no time-of-impact pass).
                let hh = h * 0.5;
                self.vehicle_island_passes(isl, hh, host, listener, cars);
                self.vehicle_island_passes(isl, hh, host, listener, cars);
            } else {
                self.log.island_steps.push(h);
                self.vehicle_island_step(isl, h, host, listener, cars);
            }
            false
        }
    }

    /// The whole scene step 0x622b60 with the given vehicles' hooks: up to two steps of at most 1/30 s; each syncs the
    /// mirrors (in the given order), runs the overlap events and the island splits, then steps **every** awake island
    /// in world island list order (newest first): an island holding one of the vehicles as in
    /// [`World::step_vehicles`] (forced awake), any other as [`World::step`] does (two half steps with flag 4; an
    /// island holding a vehicle without hooks is skipped); then the overlap events again. Unlike
    /// `step_vehicles` + `step`, the proxy moves follow the native island order across vehicle and other islands,
    /// which decides the overlap events when bodies of two islands move into or out of contact in the same step
    /// (EMU: ram suite ram_barrier_nitro frame 396, a car and a prop moving apart at the same speed). The log starts
    /// anew and holds every island step (a vehicle's solo step too).
    pub fn step_scene(&mut self, dt: f32, host: &impl StaticGeometry, listener: &mut impl ContactListener, cars: &mut [(BodyId, &mut dyn VehicleHooks)]) {
        self.log = super::world::StepLog::default();
        let hmax = if dt < MAX_STEP { dt } else { MAX_STEP };
        if !(dt > 0.001) {
            return;
        }
        for (id, _) in cars.iter() {
            assert!(self.is_vehicle(id.0 as usize), "vehicle body");
        }
        let mut rem = dt;
        let mut i = 0;
        while i < MAX_STEPS {
            let h = if rem > hmax { hmax } else { rem };
            for (id, hooks) in cars.iter() {
                self.sync_mirror(id.0 as usize, &hooks.state());
            }
            self.vehicle_islands.clear();
            self.overlap_pass();
            self.split_islands();
            let hooked: Vec<usize> = cars.iter().map(|(id, _)| self.bodies[id.0 as usize].island).collect();
            for isl in (0..self.islands.len()).rev() {
                if hooked.contains(&isl) {
                    if self.step_hooked_island(isl, h, host, listener, cars) {
                        self.log.island_steps.push(h);
                    }
                    continue;
                }
                let island = &self.islands[isl];
                if !island.alive || island.flags & Island::AWAKE == 0 {
                    continue;
                }
                if island.bodies.iter().any(|&b| self.is_vehicle(b)) {
                    continue;
                }
                if island.flags & Island::HALF_STEPS != 0 {
                    let hh = h * 0.5;
                    self.island_step(isl, hh, host, listener);
                    self.island_step(isl, hh, host, listener);
                } else {
                    self.island_step(isl, h, host, listener);
                }
            }
            self.overlap_pass();
            self.vehicle_islands.clear();
            rem = rem - h;
            i += 1;
            if !(rem > 0.001) {
                break;
            }
        }
    }

    /// Island step 0x634c30 of a shared island with flag 4: up to three passes, each followed by the time-of-impact
    /// pass while time remains (as [`World::island_step`]).
    fn vehicle_island_passes(&mut self, isl: usize, mut h: f32, host: &impl StaticGeometry, listener: &mut impl ContactListener, cars: &mut [(BodyId, &mut dyn VehicleHooks)]) {
        self.log.island_steps.push(h);
        let mut passes = 0;
        loop {
            passes += 1;
            self.vehicle_island_step(isl, h, host, listener, cars);
            if self.islands[isl].flags & Island::HALF_STEPS != 0 && passes < 3 {
                self.toi(isl, &mut h, host);
                for (id, hooks) in cars.iter_mut() {
                    let k = id.0 as usize;
                    if self.bodies[k].island == isl {
                        let b = &self.bodies[k];
                        hooks.adopt(&b.matrix, b.com, b.quat);
                    }
                }
            } else {
                h = 0.0;
            }
            if !(self.islands[isl].flags & Island::AWAKE != 0 && h > 0.0001 && passes < 3) {
                break;
            }
        }
    }

    /// One pass of the island step 0x634c30 of a shared island holding vehicle bodies.
    fn vehicle_island_step(&mut self, isl: usize, h: f32, host: &impl StaticGeometry, listener: &mut impl ContactListener, cars: &mut [(BodyId, &mut dyn VehicleHooks)]) {
        let inv_h = 1.0 / h;
        self.islands[isl].flags &= !Island::AWAKE;
        let bodies = self.islands[isl].bodies.clone();
        // The hooks of each body (index into `cars`).
        let hook_of = |b: usize| cars.iter().position(|(id, _)| id.0 as usize == b);
        let hooks: Vec<Option<usize>> = (0..self.bodies.len()).map(hook_of).collect();
        let mut hooked = 0;
        for &b in &bodies {
            if hooks[b].is_some() {
                hooked += 1;
            } else if self.is_vehicle(b) && !self.bodies[b].is_frozen() {
                self.vstats.other_vehicles += 1;
            }
        }
        if hooked > 1 {
            self.vstats.multi_vehicle_steps += 1;
        }
        let g = self.config.gravity;
        for &b in &bodies {
            if let Some(j) = hooks[b] {
                let car = &mut cars[j].1;
                let iw = car.integrate(h);
                let s = car.state();
                let body = &mut self.bodies[b];
                body.v = s.v;
                body.w = s.w;
                body.iw = Some(iw);
                continue;
            }
            let body = &mut self.bodies[b];
            if body.is_frozen() {
                continue;
            }
            let iw = body.world_inverse_inertia();
            body.iw = Some(iw);
            body.apply_gravity(g);
            body.integrate_velocity(h, &iw);
        }
        let pairs = self.islands[isl].pairs.clone();
        for &p in &pairs {
            if let PairRef::Static(b) = p {
                if let Some(j) = hooks[b] {
                    cars[j].1.static_build();
                    continue;
                }
            }
            let before = self.log.callbacks.len();
            self.contact_build(p, host, listener);
            if let PairRef::Dyn(s) = p {
                let pr = self.pairs[s].as_ref().expect("live pair");
                let (ja, jb) = (hooks[pr.a], hooks[pr.b]);
                if (ja.is_some() || jb.is_some()) && self.log.callbacks.len() > before {
                    let (a, b) = (&self.bodies[pr.a], &self.bodies[pr.b]);
                    let at = |body: &Body, c: V3| add(body.v, cross(body.w, sub(c, body.com)));
                    let speeds: Vec<f32> = self.log.callbacks[before].1.iter().map(|c| { let d = sub(at(b, c.point), at(a, c.point)); d[0] * c.normal[0] + d[1] * c.normal[1] + d[2] * c.normal[2] }).collect();
                    // Both cars of a car-car pair see the same closing speeds: 0x50a850 passes one s to both sides
                    // (0x50a99a / 0x50a9c9) [Observed]. Nothing else of the callback applies to Transformer cars: their
                    // record +0x6c holds the actor, so 0x50a620 leaves plain bumps (levels 1-3) at its creature
                    // filter, and the impact-sound type update 0x4f3320 skips records of type 8 / 0x10 (VEH-1).
                    for j in [ja, jb].into_iter().flatten() {
                        cars[j].1.contact_speeds(&speeds);
                    }
                }
            }
        }
        // Rows: the island constraint list (runs of one car's parking joints, in list order), then each pair's joints.
        let mut rows: Vec<Row> = Vec::new();
        let constraints = self.islands[isl].constraints.clone();
        // Per car (index into `cars`): its wheels in list order and the row ranges they made.
        let mut parking: Vec<(Vec<usize>, Vec<(usize, usize)>)> = vec![(Vec::new(), Vec::new()); cars.len()];
        let mut at = 0;
        while at < constraints.len() {
            let body = constraints[at].0;
            let mut end = at;
            while end < constraints.len() && constraints[end].0 == body {
                end += 1;
            }
            if let Some(j) = hooks[body] {
                let wheels: Vec<usize> = constraints[at..end].iter().map(|c| c.1).collect();
                let start = rows.len();
                cars[j].1.constraint_rows(body, &wheels, &self.bodies, &mut rows);
                parking[j].0.extend(wheels);
                parking[j].1.push((start, rows.len()));
            }
            at = end;
        }
        let constraint_end = rows.len();
        let mut static_range: Vec<(usize, usize)> = vec![(0, 0); cars.len()];
        for &p in &pairs {
            match p {
                PairRef::Static(b) => {
                    if let Some(j) = hooks[b] {
                        let start = rows.len();
                        cars[j].1.static_rows(b, &self.bodies, &mut rows);
                        static_range[j] = (start, rows.len());
                    } else {
                        for jt in &self.static_joints[b] {
                            joint_rows(jt, None, Some(b), &self.bodies, &mut rows);
                        }
                    }
                }
                PairRef::Dyn(s) => {
                    let pr = self.pairs[s].as_ref().expect("live pair");
                    for jt in &pr.joints {
                        joint_rows(jt, Some(pr.a), Some(pr.b), &self.bodies, &mut rows);
                    }
                }
            }
        }
        solve(&mut rows, &mut self.bodies, h, self.config.iterations);
        for &b in &bodies {
            if let Some(j) = hooks[b] {
                let (wheels, ranges) = &parking[j];
                let own: Vec<Row> = ranges.iter().flat_map(|&(s, e)| rows[s..e].iter().cloned()).collect();
                let (s, e) = static_range[j];
                cars[j].1.store(wheels, &own, &rows[s..e]);
            }
        }
        let mut at = constraint_end;
        for &p in &pairs {
            let joints = match p {
                PairRef::Static(b) if hooks[b].is_some() => {
                    at = static_range[hooks[b].expect("hooks")].1;
                    continue;
                }
                PairRef::Static(b) => &mut self.static_joints[b],
                PairRef::Dyn(s) => &mut self.pairs[s].as_mut().expect("live pair").joints,
            };
            for jt in joints.iter_mut() {
                jt.lambda = [rows[at].lambda, rows[at + 1].lambda, rows[at + 2].lambda];
                at += 3;
            }
        }
        let mut awake = false;
        for &b in &bodies {
            if let Some(j) = hooks[b] {
                let (dv, dw) = (self.bodies[b].dv, self.bodies[b].dw);
                let car = &mut cars[j].1;
                car.finish(dv, dw, h);
                let s = car.state();
                let body = &mut self.bodies[b];
                body.dv = [0.0; 3];
                body.dw = [0.0; 3];
                body.iw = None;
                self.sync_mirror(b, &s);
                awake = true;
                continue;
            }
            let body = &mut self.bodies[b];
            body.iw = None;
            if body.is_frozen() {
                continue;
            }
            body.apply_solver_delta();
            body.integrate_position(h);
            body.sync_matrix();
            body.update_broadphase();
            self.move_proxy(b);
            let body = &mut self.bodies[b];
            body.sleep_test(inv_h);
            awake |= !body.is_asleep();
        }
        if awake {
            self.islands[isl].flags |= Island::AWAKE;
        }
    }
}
