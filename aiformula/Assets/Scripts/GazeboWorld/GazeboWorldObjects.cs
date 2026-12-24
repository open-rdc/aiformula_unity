using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

// shihou_world.sdf の panel / dynamic_obstacle / パネル前のコーン / pylon を Play 時に置き、
// Gazebo プラグインと同じ操作を GUI と ROS 2 サービスで行えるようにする。
//   /panel/toggle_signal (std_srvs/Empty)   ColorControl: 画面の色を赤 <-> 緑
//   /pylon/setting       (std_srvs/Empty)   PylonControl: パイロンを置き直す
//   /pylon/clear         (std_srvs/Empty)   PylonControl: パイロンを消す
//   /csv_switch          (std_srvs/SetBool) PathPublisher: true=経路1(left1), false=経路2(right1)
//                                           (Gazebo では ign の Int32 サービス。ROS では SetBool にした)
// シーンに無ければ gnss_origin がある時に自動で追加される。
public class GazeboWorldObjects : MonoBehaviour
{
    [Header("メッシュ (空ならエディタではアセットパスから読む)")]
    public GameObject panelMesh;
    public GameObject screenMesh;
    public GameObject obstacleMesh;
    public GameObject coneMesh;

    [Header("配置 (shihou_world.sdf)")]
    public Vector2 panelPos = new Vector2(79.9f, 6.3f);
    public float panelYaw = 3.24f;
    [Tooltip("信号機 (panel) の大きさの倍率。1 = Gazebo と同じ。見た目・画面・当たり判定がまとめて変わる")]
    public float panelScale = 0.6f;
    public Vector2 obstaclePos = new Vector2(40f, 28f);
    public float obstacleYaw = 3.14f;
    [Tooltip("信号機の前のコーン: 信号機の位置からの相対位置 (Gazebo の x, y) [m]。panelScale 倍される。" +
             "Gazebo では panel (80.25, 4.5) に対して (79.747 / 80.25 / 80.753, 3.2)")]
    public Vector2[] panelConeOffsets = { new Vector2(-0.503f, -0.8f), new Vector2(0f, -0.8f), new Vector2(0.503f, -0.8f) };
    public float panelConeYaw = 1.5708f;

    [Header("PylonControl")]
    public string pylonPathFile = "dynamic_obstacle_left1";
    public float clearance = 20f;
    public float groupInterval = 10f;
    public float lateralRange = 3f;
    public float pylonInterval = 0.5f;
    public int groupNum = 3;
    public int minPylonNum = 2;
    public int maxPylonNum = 4;
    public string robotRootName = "ai_car1";

    [Header("GUI")]
    public bool showGui = true;
    public KeyCode guiToggleKey = KeyCode.F2;

    const string MeshDir = "Assets/simulator/models/";

    DynamicObstacle _obstacle;
    readonly List<Renderer> _screenRenderers = new List<Renderer>();
    bool _isGreen;   // Gazebo の初期色は赤
    GameObject _panelRoot;
    readonly List<GameObject> _panelCones = new List<GameObject>();
    readonly List<GameObject> _pylons = new List<GameObject>();
    List<Vector2> _pylonPath;
    readonly List<Vector2> _clearancePositions = new List<Vector2>();
    readonly System.Random _rand = new System.Random();
    int _pylonCount;
    bool _settingRequested, _clearRequested, _toggleRequested;
    Rect _win = new Rect(10, 10, 230, 240);

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void AutoAttach()
    {
        if (FindObjectOfType<GazeboWorldObjects>() != null) return;
        if (GazeboWorldUtil.Origin == null)
        {
            Debug.LogWarning("[GazeboWorldObjects] gnss_origin が無いので panel / obstacle / pylon を置きません");
            return;
        }
        new GameObject("gazebo_world_objects").AddComponent<GazeboWorldObjects>();
        Debug.Log("[GazeboWorldObjects] 自動で追加しました");
    }

    void Start()
    {
        if (GazeboWorldUtil.Origin == null) { enabled = false; return; }
        SnapOriginToGround();
        LoadMeshesInEditor();

        BuildPanel();
        // 信号機に合わせて動かし、同じ倍率で縮める
        foreach (var off in panelConeOffsets)
            _panelCones.Add(BuildCone("panel_cone", panelPos + off * (panelScale + 0.2f), panelConeYaw, dynamicBody: true, scale: panelScale));
        _obstacle = DynamicObstacle.Build(obstacleMesh, obstaclePos, obstacleYaw);
        _obstacle.transform.SetParent(transform, true);

        _pylonPath = GazeboWorldUtil.LoadCsvPath(pylonPathFile);
        // PylonControl はシミュレーション開始時の panel と ai_car1 の位置を避ける
        _clearancePositions.Add(panelPos);
        var robot = GameObject.Find(robotRootName);
        var robotBody = robot != null ? robot.GetComponentInChildren<ArticulationBody>() : null;
        if (robotBody != null) _clearancePositions.Add(GazeboWorldUtil.ToGazebo(robotBody.transform.position));
        else Debug.LogWarning($"[GazeboWorldObjects] {robotRootName} が見つからないので車の周りも避けずにパイロンを置きます");

        var ros = ROSConnection.GetOrCreateInstance();
        ros.ImplementService<EmptyRequest, EmptyResponse>("/panel/toggle_signal", _ => { _toggleRequested = true; return new EmptyResponse(); });
        ros.ImplementService<EmptyRequest, EmptyResponse>("/pylon/setting", _ => { _settingRequested = true; return new EmptyResponse(); });
        ros.ImplementService<EmptyRequest, EmptyResponse>("/pylon/clear", _ => { _clearRequested = true; return new EmptyResponse(); });
        ros.ImplementService<SetBoolRequest, SetBoolResponse>("/csv_switch", req =>
        {
            int id = req.data ? 1 : 2;
            bool changed = _obstacle.RequestPath(id);
            return new SetBoolResponse(changed, id == 1 ? _obstacle.firstFileName : _obstacle.secondFileName);
        });
        Debug.Log("[GazeboWorldObjects] ready. services: /panel/toggle_signal /pylon/setting /pylon/clear /csv_switch, GUI: " + guiToggleKey);
    }

    // gnss_origin はシーン上の車の初期位置 (地面より上に置かれていることがある) から決めたので、
    // Gazebo の z=0 (地面) に合うよう、真下の地面の高さへ下げる。GNSS の高度もこれで地面基準になる。
    void SnapOriginToGround()
    {
        Transform o = GazeboWorldUtil.Origin;
        var robot = GameObject.Find(robotRootName);
        var hits = Physics.RaycastAll(o.position + Vector3.up * 5f, Vector3.down, 50f, ~0, QueryTriggerInteraction.Ignore);
        System.Array.Sort(hits, (a, b) => a.distance.CompareTo(b.distance));
        foreach (var h in hits)
        {
            if (robot != null && h.collider.transform.IsChildOf(robot.transform)) continue;
            float dy = h.point.y - o.position.y;
            o.position = new Vector3(o.position.x, h.point.y, o.position.z);
            Debug.Log($"[GazeboWorldObjects] gnss_origin を地面 '{h.collider.name}' の高さへ {dy:+0.000;-0.000} m 移動しました");
            return;
        }
        Debug.LogWarning("[GazeboWorldObjects] gnss_origin の下に地面が見つかりません (高さはそのまま)");
    }

    void LoadMeshesInEditor()
    {
#if UNITY_EDITOR
        GameObject Load(GameObject cur, string path) =>
            cur != null ? cur : UnityEditor.AssetDatabase.LoadAssetAtPath<GameObject>(MeshDir + path);
        panelMesh = Load(panelMesh, "panel/meshes/panel3.dae");
        screenMesh = Load(screenMesh, "panel/meshes/screen.dae");
        obstacleMesh = Load(obstacleMesh, "dynamic_obstacle/meshes/human_robot6.dae");
        coneMesh = Load(coneMesh, "pylon/meshes/construction_cone.dae");
#endif
        if (panelMesh == null || screenMesh == null || obstacleMesh == null || coneMesh == null)
            Debug.LogWarning("[GazeboWorldObjects] 一部のメッシュが見つかりません (見た目なしで置きます)");
    }

    void BuildPanel()
    {
        var root = new GameObject("panel");
        _panelRoot = root;
        root.transform.SetParent(transform, false);
        root.transform.SetPositionAndRotation(GazeboWorldUtil.ToUnity(panelPos.x, panelPos.y), GazeboWorldUtil.ToUnity(panelYaw));
        root.transform.localScale = Vector3.one * panelScale;   // 足元 (原点) を中心に縮むので地面からは浮かない
        GazeboWorldUtil.AddMesh(panelMesh, root.transform, Vector3.zero, 0.3f);

        // collision: pose (-0.05, 0, 1.15, roll 1.57) の box 1.65 x 2.35 x 1.3 -> 縦 2.35, 横 1.3, 奥行 1.65
        var col = new GameObject("collision");
        col.transform.SetParent(root.transform, false);
        col.transform.localPosition = GazeboWorldUtil.Flu(-0.05f, 0, 1.15f);
        col.AddComponent<BoxCollider>().size = new Vector3(1.3f, 2.35f, 1.65f);

        var screen = new GameObject("screen");
        screen.transform.SetParent(root.transform, false);
        screen.transform.localPosition = GazeboWorldUtil.Flu(-0.02f, 0, 0);
        screen.transform.localRotation = Quaternion.Euler(0f, -180f, 0f);   // yaw 3.14
        var sm = GazeboWorldUtil.AddMesh(screenMesh, screen.transform, Vector3.zero, 0.3f);
        if (sm != null) _screenRenderers.AddRange(sm.GetComponentsInChildren<Renderer>(true));
        ApplyColor();
    }

    GameObject BuildCone(string name, Vector2 pos, float yaw, bool dynamicBody, float scale = 1f)
    {
        var go = new GameObject(name);
        go.transform.SetParent(transform, false);
        go.transform.SetPositionAndRotation(GazeboWorldUtil.ToUnity(pos.x, pos.y), GazeboWorldUtil.ToUnity(yaw));
        var mesh = GazeboWorldUtil.AddMesh(coneMesh, go.transform, Vector3.zero, 10f * scale);   // <scale>10 10 10</scale>
        if (mesh != null)
        {
            foreach (var mf in mesh.GetComponentsInChildren<MeshFilter>(true))
            {
                var mc = mf.gameObject.AddComponent<MeshCollider>();
                mc.sharedMesh = mf.sharedMesh;
                mc.convex = true;
            }
        }
        if (dynamicBody) go.AddComponent<Rigidbody>().mass = 1f;   // Fuel の construction cone は static でない
        return go;
    }

    void Update()
    {
        if (guiToggleKey != KeyCode.None && Input.GetKeyDown(guiToggleKey)) showGui = !showGui;
    }

    void FixedUpdate()
    {
        if (_toggleRequested) { _toggleRequested = false; _isGreen = !_isGreen; ApplyColor(); }
        if (_clearRequested) { _clearRequested = false; RemovePylons(); }
        if (_settingRequested)
        {
            _settingRequested = false;
            if (_pylonPath == null || _pylonPath.Count < 3) { Debug.LogError("[GazeboWorldObjects] Failed to setting pylons"); return; }
            RemovePylons();
            SpawnPylons();
        }
    }

    void ApplyColor()
    {
        Color c = _isGreen ? Color.green : Color.red;
        foreach (var r in _screenRenderers)
        {
            foreach (var m in r.materials)
            {
                m.color = c;
                m.EnableKeyword("_EMISSION");
                m.SetColor("_EmissionColor", c);
            }
        }
    }

    // PylonControl::SelectPathIndices + SpawnPylons と同じ
    void SpawnPylons()
    {
        float clr = clearance + lateralRange + (maxPylonNum - 1) * 0.5f * pylonInterval;
        var candidates = new List<int>();
        for (int i = 1; i + 1 < _pylonPath.Count; i++)
            if (_clearancePositions.All(p => (_pylonPath[i] - p).magnitude > clr)) candidates.Add(i);
        for (int i = candidates.Count - 1; i > 0; i--)
        {
            int j = _rand.Next(i + 1);
            (candidates[i], candidates[j]) = (candidates[j], candidates[i]);
        }
        var selected = new List<int>();
        foreach (int idx in candidates)
        {
            if (selected.Count >= groupNum) break;
            if (selected.All(s => (_pylonPath[s] - _pylonPath[idx]).magnitude > groupInterval)) selected.Add(idx);
        }

        foreach (int idx in selected)
        {
            Vector2 dir = (_pylonPath[idx + 1] - _pylonPath[idx - 1]).normalized;
            Vector2 normal = new Vector2(-dir.y, dir.x);
            Vector2 center = _pylonPath[idx] + normal * (float)(_rand.NextDouble() * 2 - 1) * lateralRange;
            float yaw = Mathf.Atan2(dir.y, dir.x);
            int num = _rand.Next(minPylonNum, maxPylonNum + 1);
            for (int i = 0; i < num; i++)
            {
                Vector2 p = center + normal * ((i - (num - 1) * 0.5f) * pylonInterval);
                var cone = BuildCone("pylon_" + _pylonCount++, p, yaw, dynamicBody: false);
                IgnoreObstacle(cone);
                _pylons.Add(cone);
            }
        }
        Debug.Log($"[GazeboWorldObjects] パイロンを {_pylons.Count} 本置きました ({selected.Count} か所)");
    }

    // Gazebo: pylon の collide_bitmask 0x05 と human_robot 0x0A は当たらない
    void IgnoreObstacle(GameObject cone)
    {
        if (_obstacle == null) return;
        var obCols = _obstacle.GetComponentsInChildren<Collider>(true);
        foreach (var c in cone.GetComponentsInChildren<Collider>(true))
            foreach (var o in obCols) Physics.IgnoreCollision(c, o, true);
    }

    void RemovePylons()
    {
        foreach (var p in _pylons) if (p != null) Destroy(p);
        _pylons.Clear();
    }

    void OnGUI()
    {
        if (!showGui) return;
        _win = GUI.Window(73021, _win, DrawWindow, "Gazebo objects (" + guiToggleKey + ")");
    }

    // 非表示 = 物体ごと無効にする (カメラに映らず、当たらず、障害物は止まる)。表示に戻すとその場から再開する
    bool PanelVisible => _panelRoot != null && _panelRoot.activeSelf;
    bool ObstacleVisible => _obstacle != null && _obstacle.gameObject.activeSelf;

    void SetPanelVisible(bool on)
    {
        if (_panelRoot != null) _panelRoot.SetActive(on);
        foreach (var c in _panelCones) if (c != null) c.SetActive(on);
    }

    void SetObstacleVisible(bool on)
    {
        if (_obstacle != null) _obstacle.gameObject.SetActive(on);
    }

    void DrawWindow(int id)
    {
        GUILayout.BeginHorizontal();
        if (GUILayout.Button("Panel: " + (PanelVisible ? "ON" : "OFF"))) SetPanelVisible(!PanelVisible);
        if (GUILayout.Button("Obstacle: " + (ObstacleVisible ? "ON" : "OFF"))) SetObstacleVisible(!ObstacleVisible);
        GUILayout.EndHorizontal();
        GUILayout.Space(4);

        GUILayout.Label("Obstacle path: " + (_obstacle != null ? _obstacle.CurrentFile : "-"));
        GUILayout.BeginHorizontal();
        if (GUILayout.Button("Path 1 (left1)")) _obstacle?.RequestPath(1);
        if (GUILayout.Button("Path 2 (right1)")) _obstacle?.RequestPath(2);
        GUILayout.EndHorizontal();

        GUILayout.Space(4);
        GUILayout.Label("Panel color: " + (_isGreen ? "GREEN" : "RED"));
        if (GUILayout.Button("Toggle color")) _toggleRequested = true;

        GUILayout.Space(4);
        GUILayout.Label("Pylons: " + _pylons.Count);
        GUILayout.BeginHorizontal();
        if (GUILayout.Button("Set")) _settingRequested = true;
        if (GUILayout.Button("Clear")) _clearRequested = true;
        GUILayout.EndHorizontal();
        GUI.DragWindow();
    }
}
