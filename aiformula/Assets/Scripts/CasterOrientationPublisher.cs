using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

// 従動輪 (キャスター) の向きを Gazebo と同じ /caster_orientation (std_msgs/Float64, rad) に出す。
// Gazebo では caster_position_relay.py が caster_yaw_wheel 関節の角度をそのまま出している。
// 角度は車体 (chassis) に対する caster_yaw の向きで、上から見て反時計回りが正 (ROS の右手系)。
// /cmd_caster と同じ符号になる (直進 0、cmd_caster = -steering_angle)。
//
// シーンに手で付けなくても、Play 開始時に caster_yaw を持つロボットへ自動で付く。
[DisallowMultipleComponent]
public class CasterOrientationPublisher : MonoBehaviour
{
    public string topic = "/caster_orientation";
    [Tooltip("配信周期 [Hz] (物理の更新ごとに最大 1 回)")]
    public float rate = 50f;
    public string casterYawName = "caster_yaw";

    ArticulationBody _root, _casterYaw;
    Quaternion _restRel;
    ROSConnection _ros;
    float _next;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void AutoAttach()
    {
        if (FindObjectOfType<CasterOrientationPublisher>() != null) return;
        foreach (var body in FindObjectsOfType<ArticulationBody>())
        {
            if (body.name != "caster_yaw") continue;
            var root = body.GetComponentInParent<ArticulationBody>();
            while (root != null && !root.isRoot && root.transform.parent != null)
            {
                var p = root.transform.parent.GetComponentInParent<ArticulationBody>();
                if (p == null) break;
                root = p;
            }
            if (root == null) continue;
            root.gameObject.AddComponent<CasterOrientationPublisher>();
            Debug.Log($"[CasterOrientationPublisher] '{root.name}' に自動で追加しました");
            return;
        }
    }

    void Start()
    {
        _root = GetComponent<ArticulationBody>();
        if (_root == null) _root = GetComponentInParent<ArticulationBody>();
        foreach (var b in GetComponentsInChildren<ArticulationBody>(true))
            if (b.name == casterYawName) { _casterYaw = b; break; }
        if (_root == null || _casterYaw == null)
        {
            Debug.LogError($"[CasterOrientationPublisher] '{casterYawName}' が見つかりません");
            enabled = false;
            return;
        }
        // Play 開始時の向きを 0 (直進) とする
        _restRel = Quaternion.Inverse(_root.transform.rotation) * _casterYaw.transform.rotation;
        _ros = ROSConnection.GetOrCreateInstance();
        _ros.RegisterPublisher<Float64Msg>(topic);
        Debug.Log($"[CasterOrientationPublisher] ready. topic='{topic}' {rate}Hz");
    }

    // 車体に対するキャスターの向き [rad]。上から見て反時計回りが正
    public float AngleRad()
    {
        Quaternion rel = Quaternion.Inverse(_root.transform.rotation) * _casterYaw.transform.rotation;
        Vector3 restFwd = Quaternion.Inverse(_restRel) * Vector3.forward;
        Vector3 now = Vector3.ProjectOnPlane(rel * restFwd, Vector3.up);
        // Unity の SignedAngle は上 (+Y) 回りで、上から見て時計回りが正 -> ROS に合わせて符号を反転
        return -Vector3.SignedAngle(Vector3.forward, now, Vector3.up) * Mathf.Deg2Rad;
    }

    void FixedUpdate()
    {
        if (Time.time < _next) return;
        _next = Time.time + 1f / Mathf.Max(rate, 1f) - 1e-4f;
        _ros.Publish(topic, new Float64Msg(AngleRad()));
    }
}
