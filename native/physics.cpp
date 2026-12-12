// Private C ABI. Only World crosses the boundary as a pointer. Body and joint
// tokens are never reused when Jolt recycles a slot, including across worlds.
#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <atomic>
#include <cmath>
#include <unordered_map>
#include <vector>

namespace {
using namespace JPH;
using Token = uint64_t;
std::atomic<Token> next_token{1};

struct Runtime {
    Runtime() {
        RegisterDefaultAllocator();
        Factory::sInstance = new Factory();
        RegisterTypes();
    }
    ~Runtime() {
        UnregisterTypes();
        delete Factory::sInstance;
        Factory::sInstance = nullptr;
    }
};

// Low byte = membership bits, high byte = accepted categories.
struct Layers final : BroadPhaseLayerInterface, ObjectLayerPairFilter {
    uint GetNumBroadPhaseLayers() const override { return 1; }
    BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer) const override { return BroadPhaseLayer(0); }
    bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return (a & (b >> 8)) && (b & (a >> 8)); }
};

struct Contact {
    Token a, b;
    RVec3 point;
    Vec3 normal;
    int kind;
    bool sensor;
};

struct Listener final : ContactListener {
    std::vector<Contact> events;
    // Removed callbacks may run after destruction. Keep the tokens and last
    // contact data without looking up bodies or calling back into Ferron.
    std::unordered_map<SubShapeIDPair, Contact> active;

    void record(const Body &a, const Body &b, const ContactManifold &m, int kind) {
        SubShapeIDPair key(a.GetID(), m.mSubShapeID1, b.GetID(), m.mSubShapeID2);
        Contact event{a.GetUserData(),
                      b.GetUserData(),
                      m.GetWorldSpaceContactPointOn1(0),
                      m.mWorldSpaceNormal,
                      kind,
                      a.IsSensor() || b.IsSensor()};
        active.insert_or_assign(key, event);
        events.push_back(event);
    }
    void OnContactAdded(const Body &a, const Body &b, const ContactManifold &m, ContactSettings &) override {
        record(a, b, m, 0);
    }
    void OnContactPersisted(const Body &a, const Body &b, const ContactManifold &m,
                            ContactSettings &) override {
        record(a, b, m, 1);
    }
    void OnContactRemoved(const SubShapeIDPair &key) override {
        auto found = active.find(key);
        if (found == active.end())
            return;
        found->second.kind = 2;
        events.push_back(found->second);
        active.erase(found);
    }
};

struct Joint {
    Token a, b;
    Ref<Constraint> constraint;
};

struct World {
    Layers layers;
    ObjectVsBroadPhaseLayerFilter broad;
    Listener listener;
    TempAllocatorMalloc temp;
    JobSystemSingleThreaded jobs{cMaxPhysicsJobs};
    PhysicsSystem sim;
    std::unordered_map<Token, Body *> bodies;
    std::unordered_map<Token, Joint> joints;

    explicit World(Vec3 gravity) {
        sim.Init(8192, 0, 32768, 16384, layers, broad, layers);
        sim.SetGravity(gravity);
        sim.SetContactListener(&listener);
    }
    BodyInterface &api() { return sim.GetBodyInterface(); }
    Body *find(Token id) const {
        auto it = bodies.find(id);
        return it == bodies.end() ? nullptr : it->second;
    }
    // The solver skips sleeping bodies. Explicit changes to their support
    // (including static platforms) need to wake nearby and constrained bodies.
    void wake_neighbors(const Body &body) {
        AABox box = body.GetWorldSpaceBounds();
        box.ExpandBy(Vec3::sReplicate(sim.GetPhysicsSettings().mSpeculativeContactDistance));
        api().ActivateBodiesInAABox(box, {}, DefaultObjectLayerFilter(layers, body.GetObjectLayer()));
    }
    void wake_ends(const Joint &joint) {
        for (auto key : {joint.a, joint.b}) {
            auto *body = find(key);
            if (body->IsDynamic())
                api().ActivateBody(body->GetID());
        }
    }
    void destroy(BodyID id) {
        api().RemoveBody(id);
        api().DestroyBody(id);
    }
    ~World() {
        sim.SetContactListener(nullptr);
        for (auto &entry : joints)
            sim.RemoveConstraint(entry.second.constraint);
        joints.clear();
        for (auto &entry : bodies)
            destroy(entry.second->GetID());
    }
};

bool valid(double x) { return std::abs(x) <= 1.0e9; }
bool valid(const double *p, size_t n) {
    for (size_t i = 0; i < n; ++i)
        if (!valid(p[i]))
            return false;
    return true;
}
bool dimension(double x) { return x >= 0.001 && x <= 1.0e5; }
Vec3 vec(const double *p) { return Vec3(float(p[0]), float(p[1]), float(p[2])); }
RVec3 pos(const double *p) { return RVec3(p[0], p[1], p[2]); }
Quat quat(const double *p) { return Quat(float(p[0]), float(p[1]), float(p[2]), float(p[3])); }
template <typename V> void write3(double *out, const V &v) {
    out[0] = v.GetX();
    out[1] = v.GetY();
    out[2] = v.GetZ();
}

RefConst<Shape> shape(int32_t type, const double *p) {
    if (!dimension(p[0]))
        return nullptr;
    switch (type) {
    case 0:
        if (!dimension(p[1]) || !dimension(p[2]))
            return nullptr;
        return new BoxShape(vec(p) * 0.5f, std::min(0.05f, vec(p).ReduceMin() * 0.2f));
    case 1:
        return new SphereShape(float(p[0]));
    case 2:
        if (!dimension(p[1]))
            return nullptr;
        return new CapsuleShape(float(p[0]) * 0.5f, float(p[1]));
    case 3:
        if (!dimension(p[1]))
            return nullptr;
        return new CylinderShape(float(p[0]) * 0.5f, float(p[1]), 0.0f);
    default:
        return nullptr;
    }
}

struct Query final : BodyFilter {
    int64_t mask;
    bool sensors;
    bool ShouldCollideLocked(const Body &b) const override {
        return (sensors || !b.IsSensor()) && (b.GetObjectLayer() & mask);
    }
};
} // namespace

extern "C" {
World *fp3_open(double x, double y, double z) {
    if (!valid(x) || !valid(y) || !valid(z))
        return nullptr;
    static Runtime runtime;
    return new World(Vec3(float(x), float(y), float(z)));
}
void fp3_close(World *world) { delete world; }

Token fp3_add(World *w, int32_t motion, int32_t type, int64_t category, int64_t mask, int32_t sensor,
              int32_t continuous, const double *p, size_t n) {
    // Dimensions[3], position[3], orientation[4], velocities[6], mass,
    // friction, restitution, gravity scale, linear damping, angular damping.
    if (n != 22 || !valid(p, n) || motion < 0 || motion > 2 || category < 1 || category > 255 || mask < 0 ||
        mask > 255 || p[16] < 0.0001 || p[17] < 0 || p[18] < 0 || p[18] > 1 || p[20] < 0 || p[21] < 0 ||
        quat(p + 6).LengthSq() < 1e-12f)
        return 0;
    auto geometry = shape(type, p);
    if (!geometry)
        return 0;
    BodyCreationSettings info(geometry, pos(p + 3), quat(p + 6).Normalized(), EMotionType(motion),
                              ObjectLayer(category | (mask << 8)));
    info.mUserData = next_token++;
    info.mIsSensor = sensor != 0;
    info.mCollideKinematicVsNonDynamic = motion == 1;
    info.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
    info.mMassPropertiesOverride.mMass = float(p[16]);
    info.mFriction = float(p[17]);
    info.mRestitution = float(p[18]);
    info.mGravityFactor = float(p[19]);
    info.mLinearDamping = float(p[20]);
    info.mAngularDamping = float(p[21]);
    if (motion != 0) {
        info.mLinearVelocity = vec(p + 10);
        info.mAngularVelocity = vec(p + 13);
        if (continuous && !sensor)
            info.mMotionQuality = EMotionQuality::LinearCast;
    }
    Body *body = w->api().CreateBody(info);
    if (!body)
        return 0;
    w->bodies.emplace(info.mUserData, body);
    w->api().AddBody(body->GetID(), body->IsStatic() ? EActivation::DontActivate : EActivation::Activate);
    if (body->IsStatic())
        w->wake_neighbors(*body);
    return info.mUserData;
}

int32_t fp3_remove(World *w, Token id) {
    auto *body = w->find(id);
    if (!body)
        return 0;
    w->wake_neighbors(*body);
    for (auto it = w->joints.begin(); it != w->joints.end();) {
        if (it->second.a == id || it->second.b == id) {
            w->sim.RemoveConstraint(it->second.constraint);
            w->wake_ends(it->second);
            it = w->joints.erase(it);
        } else {
            ++it;
        }
    }
    w->destroy(body->GetID());
    w->bodies.erase(id);
    return 1;
}

int32_t fp3_state(World *w, Token id, double *out) {
    auto *body = w->find(id);
    if (!body)
        return 0;
    write3(out, body->GetPosition());
    auto rotation = body->GetRotation();
    write3(out + 3, rotation);
    out[6] = rotation.GetW();
    write3(out + 7, body->GetLinearVelocity());
    write3(out + 10, body->GetAngularVelocity());
    return body->IsActive() ? 2 : 1;
}

int32_t fp3_transform(World *w, Token id, const double *p, size_t n, double seconds) {
    auto *body = w->find(id);
    if (!body || n != 7 || !valid(p, n) || quat(p + 3).LengthSq() < 1e-12f)
        return 0;
    auto rotation = quat(p + 3).Normalized();
    if (seconds == 0) {
        w->wake_neighbors(*body);
        for (auto &entry : w->joints) {
            if (entry.second.a == id || entry.second.b == id)
                w->wake_ends(entry.second);
        }
        auto mode = body->IsStatic() ? EActivation::DontActivate : EActivation::Activate;
        w->api().SetPositionAndRotation(body->GetID(), pos(p), rotation, mode);
        if (body->IsStatic())
            w->wake_neighbors(*body);
    } else {
        if (!body->IsKinematic() || !(seconds >= 1e-6 && seconds <= 1))
            return 0;
        w->api().MoveKinematic(body->GetID(), pos(p), rotation, float(seconds));
    }
    return 1;
}

int32_t fp3_apply(World *w, Token id, int32_t mode, double x, double y, double z) {
    auto *body = w->find(id);
    if (!body || body->IsStatic() || !valid(x) || !valid(y) || !valid(z))
        return 0;
    if (mode >= 2 && !body->IsDynamic())
        return 0;
    auto key = body->GetID();
    auto v = Vec3(float(x), float(y), float(z));
    switch (mode) {
    case 0:
        w->api().SetLinearVelocity(key, v);
        break;
    case 1:
        w->api().SetAngularVelocity(key, v);
        break;
    case 2:
        w->api().AddImpulse(key, v);
        break;
    case 3:
        w->api().AddAngularImpulse(key, v);
        break;
    case 4:
        w->api().AddForce(key, v);
        break;
    case 5:
        w->api().AddTorque(key, v);
        break;
    default:
        return 0;
    }
    return 1;
}

int32_t fp3_step(World *w, double seconds) {
    if (!(seconds >= 1e-6 && seconds <= 1))
        return 0;
    w->listener.events.clear();
    auto error = w->sim.Update(float(seconds), 1, &w->temp, &w->jobs);
    return error == EPhysicsUpdateError::None ? 1 : -1;
}
int64_t fp3_count(World *w) { return int64_t(w->listener.events.size()); }
int32_t fp3_contact(World *w, int64_t index, Token *pair, double *out) {
    const auto &event = w->listener.events.at(size_t(index));
    pair[0] = event.a;
    pair[1] = event.b;
    write3(out, event.point);
    write3(out + 3, event.normal);
    out[6] = event.sensor ? 1 : 0;
    return event.kind;
}

Token fp3_ray(World *w, const double *p, size_t n, int64_t mask, int32_t sensors, double *out) {
    if (n != 6 || !valid(p, n) || mask < 0 || mask > 255 || vec(p + 3).IsNearZero())
        return 0;
    Query filter;
    filter.mask = mask;
    filter.sensors = sensors != 0;
    RRayCast ray(pos(p), vec(p + 3));
    RayCastResult hit;
    if (!w->sim.GetNarrowPhaseQuery().CastRay(ray, hit, {}, {}, filter))
        return 0;
    auto *body = w->sim.GetBodyLockInterfaceNoLock().TryGetBody(hit.mBodyID);
    auto point = ray.GetPointOnRay(hit.mFraction);
    write3(out, point);
    write3(out + 3, hit.mFraction == 0 ? -ray.mDirection.Normalized()
                                       : body->GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, point));
    out[6] = hit.mFraction;
    return body->GetUserData();
}

Token fp3_joint(World *w, Token a, Token b, const double *p, size_t n) {
    auto *first = w->find(a);
    auto *second = w->find(b);
    if (!first || !second || first == second || (!first->IsDynamic() && !second->IsDynamic()) || !valid(p, n))
        return 0;
    Ref<Constraint> joint;
    if (n == 3) {
        PointConstraintSettings info;
        info.mPoint1 = info.mPoint2 = pos(p);
        joint = info.Create(*first, *second);
    } else if (n == 8 && p[6] >= 0 && p[7] >= p[6]) {
        DistanceConstraintSettings info;
        info.mPoint1 = pos(p);
        info.mPoint2 = pos(p + 3);
        info.mMinDistance = float(p[6]);
        info.mMaxDistance = float(p[7]);
        joint = info.Create(*first, *second);
    } else
        return 0;
    Token id = next_token++;
    w->sim.AddConstraint(joint);
    auto entry = w->joints.emplace(id, Joint{a, b, joint});
    w->wake_ends(entry.first->second);
    return id;
}
int32_t fp3_detach(World *w, Token id) {
    auto it = w->joints.find(id);
    if (it == w->joints.end())
        return 0;
    w->sim.RemoveConstraint(it->second.constraint);
    w->wake_ends(it->second);
    w->joints.erase(it);
    return 1;
}
}
