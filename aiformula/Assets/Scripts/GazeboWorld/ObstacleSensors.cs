using System;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using RosMessageTypes.Geometry;
using RosMessageTypes.BuiltinInterfaces;
using UnitySensors.Sensor.GNSS;

// dynamic_obstacle の gps_sensor / imu_sensor と同じトピックを出す (gazebo_ignition.launch.py の bridge と同じ名前)。
//   /obstacle/navsat (sensor_msgs/NavSatFix) 5 Hz : 緯度経度は車の /navsat と同じ gnss_origin の GeoCoordinateSystem で計算
//   /obstacle/imu    (sensor_msgs/Imu)      20 Hz: 姿勢 (ENU 基準)、角速度・加速度 (重力を含む、機体座標 FLU)
public class ObstacleSensors : MonoBehaviour
{
    public string navsatTopic = "/obstacle/navsat";
    public float navsatRate = 5f;
    public string imuTopic = "/obstacle/imu";
    public float imuRate = 20f;
    public string frameId = "human_robot";

    ArticulationBody _body;
    GeoCoordinateSystem _geo;
    ROSConnection _ros;
    float _nextNav, _nextImu;
    Vector3 _prevVel;
    bool _havePrev;

    void Start()
    {
        _body = GetComponent<ArticulationBody>();
        var o = GazeboWorldUtil.Origin;
        _geo = o != null ? o.GetComponent<GeoCoordinateSystem>() : null;
        if (_geo == null) Debug.LogWarning("[ObstacleSensors] gnss_origin に GeoCoordinateSystem が無いので /obstacle/navsat は出しません");
        _ros = ROSConnection.GetOrCreateInstance();
        _ros.RegisterPublisher<NavSatFixMsg>(navsatTopic);
        _ros.RegisterPublisher<ImuMsg>(imuTopic);
    }

    HeaderMsg Header()
    {
        double now = Time.timeAsDouble;
        int sec = (int)Math.Floor(now);
        return new HeaderMsg { stamp = new TimeMsg(sec, (uint)((now - sec) * 1e9)), frame_id = frameId };
    }

    void FixedUpdate()
    {
        if (_body == null) return;

        // 加速度は毎ステップの速度差から求める
        Vector3 vel = _body.velocity;
        Vector3 accWorld = _havePrev ? (vel - _prevVel) / Time.fixedDeltaTime : Vector3.zero;
        _prevVel = vel; _havePrev = true;

        if (_geo != null && Time.time >= _nextNav)
        {
            _nextNav = Time.time + 1f / Mathf.Max(navsatRate, 0.1f);
            var c = _geo.GetCoordinate(transform.position);
            _ros.Publish(navsatTopic, new NavSatFixMsg
            {
                header = Header(),
                status = new NavSatStatusMsg(NavSatStatusMsg.STATUS_FIX, NavSatStatusMsg.SERVICE_GPS),
                latitude = c.latitude,
                longitude = c.longitude,
                altitude = c.altitude,
                position_covariance = new double[9],
                position_covariance_type = NavSatFixMsg.COVARIANCE_TYPE_UNKNOWN,
            });
        }

        if (Time.time >= _nextImu)
        {
            _nextImu = Time.time + 1f / Mathf.Max(imuRate, 0.1f);
            // 姿勢: gnss_origin (ENU) から見た回転を ROS の向きに直す
            Quaternion rel = Quaternion.Inverse(GazeboWorldUtil.Origin.rotation) * transform.rotation;
            Vector3 fwd = rel * Vector3.forward, up = rel * Vector3.up;
            // Unity local (x=東, y=上, z=北) -> ENU (x=東, y=北, z=上)
            Vector3 f = new Vector3(fwd.x, fwd.z, fwd.y), u = new Vector3(up.x, up.z, up.y);
            Vector3 l = Vector3.Cross(u, f);   // 右手系で前 x 上 = 左
            var q = FromAxes(f, l, u);

            Vector3 wl = transform.InverseTransformDirection(_body.angularVelocity);
            Vector3 al = transform.InverseTransformDirection(accWorld - Physics.gravity);   // 静止時は上向き +9.8
            _ros.Publish(imuTopic, new ImuMsg
            {
                header = Header(),
                orientation = q,
                orientation_covariance = new double[9],
                // Unity の左手系 (x 右, y 上, z 前) -> FLU (x 前, y 左, z 上)。回転は左手系なので符号が逆
                angular_velocity = new Vector3Msg(-wl.z, wl.x, -wl.y),
                angular_velocity_covariance = new double[9],
                linear_acceleration = new Vector3Msg(al.z, -al.x, al.y),
                linear_acceleration_covariance = new double[9],
            });
        }
    }

    // 右手系の正規直交基底 (x, y, z 軸) から四元数を作る
    static QuaternionMsg FromAxes(Vector3 x, Vector3 y, Vector3 z)
    {
        double m00 = x.x, m01 = y.x, m02 = z.x;
        double m10 = x.y, m11 = y.y, m12 = z.y;
        double m20 = x.z, m21 = y.z, m22 = z.z;
        double tr = m00 + m11 + m22, qw, qx, qy, qz;
        if (tr > 0)
        {
            double s = Math.Sqrt(tr + 1.0) * 2;
            qw = 0.25 * s; qx = (m21 - m12) / s; qy = (m02 - m20) / s; qz = (m10 - m01) / s;
        }
        else if (m00 > m11 && m00 > m22)
        {
            double s = Math.Sqrt(1.0 + m00 - m11 - m22) * 2;
            qw = (m21 - m12) / s; qx = 0.25 * s; qy = (m01 + m10) / s; qz = (m02 + m20) / s;
        }
        else if (m11 > m22)
        {
            double s = Math.Sqrt(1.0 + m11 - m00 - m22) * 2;
            qw = (m02 - m20) / s; qx = (m01 + m10) / s; qy = 0.25 * s; qz = (m12 + m21) / s;
        }
        else
        {
            double s = Math.Sqrt(1.0 + m22 - m00 - m11) * 2;
            qw = (m10 - m01) / s; qx = (m02 + m20) / s; qy = (m12 + m21) / s; qz = 0.25 * s;
        }
        return new QuaternionMsg(qx, qy, qz, qw);
    }
}
