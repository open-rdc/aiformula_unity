using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Geometry;

// Gazebo の dynamic_obstacle (human_robot) を 4 輪の ArticulationBody で作り、
// DiffDrive + FollowPath + PathPublisher と同じ動きをさせる。
//   PathPublisher: csv 1=dynamic_obstacle_left1 / 2=right1 を UTM -> 最初の点基準 -> 2 次 B スプライン 100 点
//   FollowPath   : 最寄り点+2 から追従、2 m 以内で次の点へ、終点で 1/2 をランダムに選び直す。
//                  角速度 = PID(p,i,d)(目標方位 - yaw)、直進速度は一定 1.39 m/s
//   DiffDrive    : wheel_separation 0.58, wheel_radius 0.08、左右 2 輪ずつ
public class DynamicObstacle : MonoBehaviour
{
    [Header("経路 (PathPublisher)")]
    public string firstFileName = "dynamic_obstacle_left1";
    public string secondFileName = "dynamic_obstacle_right1";

    [Header("追従 (FollowPath)")]
    public float threshold = 2.0f;
    public float linearVel = 1.39f;
    public float pGain = 1.0f, iGain = 0.0f, dGain = 0.14f;

    [Header("駆動 (DiffDrive)")]
    public float wheelSeparation = 0.58f;
    public float wheelRadius = 0.08f;
    public float wheelForceLimit = 84.4f;   // Gazebo の <effort>
    public float wheelDamping = 1000f;
    [Tooltip("後輪の摩擦係数。4 輪とも同じ摩擦 (地面の HighFriction で 1) だと横滑りできず、" +
             "左右の速度差でほとんど曲がれない (指令の約 1% しか回らなかった)。後輪を滑らせて前輪の速度差で曲がる")]
    public float rearWheelFriction = 0.05f;

    public string CurrentFile { get; private set; } = "";

    [Header("ROS (gazebo_ignition.launch.py の bridge と同じ名前)")]
    public string cmdTopic = "/cmd_vel_obstacle";   // FollowPath が出す指令
    public float cmdRate = 30f;
    ROSConnection _ros;
    float _nextCmd;
    float _lastV, _lastW;

    ArticulationBody _body;
    readonly List<ArticulationBody> _left = new List<ArticulationBody>();
    readonly List<ArticulationBody> _right = new List<ArticulationBody>();
    List<Vector2> _path = new List<Vector2>();
    bool _initialized, _idxSet;
    int _idx;
    double _prevErr, _iErr;
    readonly System.Random _rand = new System.Random();
    int _requestedFile;   // 0: なし, 1/2: GUI/サービスから要求された経路

    public static DynamicObstacle Build(GameObject bodyMesh, Vector2 gzPos, float gzYaw)
    {
        var root = new GameObject("human_robot");
        // body リンクはモデル原点の 0.15 m 上
        root.transform.SetPositionAndRotation(GazeboWorldUtil.ToUnity(gzPos.x, gzPos.y, 0.15 + 0.01),
                                              GazeboWorldUtil.ToUnity(gzYaw));
        var body = root.AddComponent<ArticulationBody>();
        body.mass = 30f;
        body.automaticInertiaTensor = false;
        body.inertiaTensor = Vector3.one * 4.56667f;
        body.inertiaTensorRotation = Quaternion.identity;

        var col = new GameObject("collision");
        col.transform.SetParent(root.transform, false);
        col.transform.localPosition = GazeboWorldUtil.Flu(0, 0, 0.15f);
        var box = col.AddComponent<BoxCollider>();
        box.size = new Vector3(0.580f, 0.1f, 0.612f);

        var vis = new GameObject("visual");
        vis.transform.SetParent(root.transform, false);
        GazeboWorldUtil.AddMesh(bodyMesh, vis.transform, GazeboWorldUtil.Flu(0, 0, -0.1f), 0.2f);

        var ob = root.AddComponent<DynamicObstacle>();
        ob._body = body;
        // front: body から (+0.306, ±0.306)、back: caster_frame (-0.306,0) から (0, ±0.306)
        ob.AddWheel(root.transform, "left_frontwheel", 0.306f, 0.306f, true, false);
        ob.AddWheel(root.transform, "right_frontwheel", 0.306f, -0.306f, false, false);
        ob.AddWheel(root.transform, "left_backwheel", -0.306f, 0.306f, true, true);
        ob.AddWheel(root.transform, "right_backwheel", -0.306f, -0.306f, false, true);
        root.AddComponent<ObstacleSensors>();
        return ob;
    }

    void AddWheel(Transform parent, string name, float x, float y, bool left, bool rear)
    {
        var go = new GameObject(name);
        go.transform.SetParent(parent, false);
        go.transform.localPosition = GazeboWorldUtil.Flu(x, y, 0f);
        go.transform.localRotation = Quaternion.identity;
        var ab = go.AddComponent<ArticulationBody>();
        ab.mass = 1f;
        ab.jointType = ArticulationJointType.RevoluteJoint;
        ab.anchorRotation = Quaternion.identity;   // 回転軸 = 車体の Unity X 軸 (Gazebo の -y)
        ab.twistLock = ArticulationDofLock.FreeMotion;
        var d = ab.xDrive;
        d.stiffness = 0f;
        d.damping = wheelDamping;
        d.forceLimit = wheelForceLimit;
        d.targetVelocity = 0f;
        ab.xDrive = d;
        var sc = go.AddComponent<SphereCollider>();   // 円柱 (r=0.08) の代わりに球: メッシュ接触の振動を避ける
        sc.radius = wheelRadius;
        // 地面 (Plane) の HighFriction は frictionCombine = Maximum なので、マテリアルでは下げられない。
        // 接触ごとに摩擦を上書きする (Contact Modification)。
        if (rear) ContactFrictionOverride.Register(sc, rearWheelFriction);
        (left ? _left : _right).Add(ab);
    }

    // GUI / サービスから経路を切り替える (Gazebo の /csv_switch と同じ: 同じ経路なら false)
    public bool RequestPath(int fileId)
    {
        string name = fileId == 1 ? firstFileName : secondFileName;
        bool changed = name != CurrentFile;
        _requestedFile = fileId;
        return changed;
    }

    bool SwitchCsv(int fileId)
    {
        string name = fileId == 1 ? firstFileName : secondFileName;
        if (name == CurrentFile)
        {
            // Gazebo: "CSV not changed" -> 同じ経路のまま最寄り点からやり直す
            _idxSet = false;
            return false;
        }
        var raw = GazeboWorldUtil.LoadCsvPath(name);
        _path = GazeboWorldUtil.InterpolateSpline(raw, 2, 100);
        CurrentFile = name;
        _idxSet = false;
        Debug.Log($"[DynamicObstacle] 経路を {name} に変更 ({_path.Count} 点)");
        return true;
    }

    void Start()
    {
        _ros = ROSConnection.GetOrCreateInstance();
        _ros.RegisterPublisher<TwistMsg>(cmdTopic);
    }

    void PublishCmd()
    {
        if (_ros == null || Time.time < _nextCmd) return;
        _nextCmd = Time.time + 1f / Mathf.Max(cmdRate, 1f);
        _ros.Publish(cmdTopic, new TwistMsg(new Vector3Msg(_lastV, 0, 0), new Vector3Msg(0, 0, _lastW)));
    }

    void FixedUpdate()
    {
        if (_body == null) return;
        PublishCmd();

        if (_requestedFile != 0)
        {
            SwitchCsv(_requestedFile);
            _requestedFile = 0;
            _initialized = true;
        }

        if (!_initialized)
        {
            SwitchCsv(_rand.Next(2) + 1);
            _initialized = true;
            return;
        }

        if (_path.Count == 0) { Drive(0, 0); return; }

        Vector2 pos = GazeboWorldUtil.ToGazebo(transform.position);
        double yaw = GazeboWorldUtil.YawToGazebo(transform);

        if (!_idxSet)
        {
            int closest = 0; float best = float.MaxValue;
            for (int i = 0; i < _path.Count; i++)
            {
                float dd = (_path[i] - pos).magnitude;
                if (dd < best) { best = dd; closest = i; }
            }
            _idx = (closest + 2) % _path.Count;
            _idxSet = true;
        }

        if (_idx >= _path.Count)
        {
            Drive(0, 0);
            SwitchCsv(_rand.Next(2) + 1);
            return;
        }

        // updateTargetIndex
        float dist = (_path[_idx] - pos).magnitude;
        if (dist < threshold && _idx < _path.Count - 1) _idx++;
        if (_idx == _path.Count - 1 && dist < 0.5f)
        {
            Drive(0, 0);
            _idx++;
            return;
        }

        Vector2 tgt = _path[_idx];
        double target = System.Math.Atan2(tgt.y - pos.y, tgt.x - pos.x);
        double th = target - yaw;
        th = System.Math.Atan2(System.Math.Sin(th), System.Math.Cos(th));

        // ignition::math::PID::Update は -(p*e + i*∫e + d*de/dt) を返し、FollowPath がそれに -1 を掛ける
        double dt = Time.fixedDeltaTime;
        _iErr += th * dt;
        double de = (th - _prevErr) / dt;
        _prevErr = th;
        double w = pGain * th + iGain * _iErr + dGain * de;
        Drive(linearVel, (float)w);
    }

    void Drive(float v, float w)
    {
        _lastV = v; _lastW = w;
        float wl = (v - w * wheelSeparation * 0.5f) / wheelRadius * Mathf.Rad2Deg;
        float wr = (v + w * wheelSeparation * 0.5f) / wheelRadius * Mathf.Rad2Deg;
        foreach (var b in _left) SetVel(b, wl);
        foreach (var b in _right) SetVel(b, wr);
    }

    static void SetVel(ArticulationBody b, float degPerSec)
    {
        var d = b.xDrive;
        d.targetVelocity = degPerSec;
        b.xDrive = d;
    }

}

// 登録したコライダーの接触の摩擦係数を、相手のマテリアルや合成方法に関係なく上書きする。
// Physics.ContactModifyEvent は物理スレッドから呼ばれるので lock で守る。
public static class ContactFrictionOverride
{
    static readonly Dictionary<int, float> _friction = new Dictionary<int, float>();
    static bool _hooked;

    public static void Register(Collider c, float friction)
    {
        c.hasModifiableContacts = true;
        lock (_friction) _friction[c.GetInstanceID()] = friction;
        if (!_hooked)
        {
            Physics.ContactModifyEvent += OnModify;
            _hooked = true;
        }
    }

    static void OnModify(PhysicsScene scene, Unity.Collections.NativeArray<ModifiableContactPair> pairs)
    {
        lock (_friction)
        {
            for (int j = 0; j < pairs.Length; j++)
            {
                var pair = pairs[j];
                if (!_friction.TryGetValue(pair.colliderInstanceID, out float f) &&
                    !_friction.TryGetValue(pair.otherColliderInstanceID, out f)) continue;
                for (int i = 0; i < pair.contactCount; i++)
                {
                    pair.SetStaticFriction(i, f);
                    pair.SetDynamicFriction(i, f);
                }
            }
        }
    }

    // Play を止めたときに登録を消す (ドメインリロードなしでも次の Play に残らないように)
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.SubsystemRegistration)]
    static void Reset()
    {
        if (_hooked) Physics.ContactModifyEvent -= OnModify;
        _hooked = false;
        lock (_friction) _friction.Clear();
    }
}
