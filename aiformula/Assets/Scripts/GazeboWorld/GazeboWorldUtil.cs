using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;

// Gazebo (shihou_world.sdf) <-> Unity の座標変換と、Gazebo プラグインと同じ経路計算。
// Gazebo の世界座標は ENU (x=東, y=北, z=上)。Unity では gnss_origin がその原点・向き
// (local +X=東, +Z=北, +Y=上) に置かれている (GnssOriginFixer で配置済み)。
public static class GazeboWorldUtil
{
    static Transform _origin;

    public static Transform Origin
    {
        get
        {
            if (_origin == null)
            {
                var go = GameObject.Find("gnss_origin");
                if (go != null) _origin = go.transform;
            }
            return _origin;
        }
    }

    // Gazebo の点 (x, y, z) -> Unity の世界座標
    public static Vector3 ToUnity(double x, double y, double z = 0.0)
    {
        return Origin.TransformPoint(new Vector3((float)x, (float)z, (float)y));
    }

    // Gazebo の yaw (東から反時計回り, rad) -> Unity の回転。
    // 返す回転の +Z が Gazebo モデルの +x、-X が +y (ROS の FLU と同じ対応)。
    public static Quaternion ToUnity(double yaw)
    {
        return Origin.rotation * Quaternion.Euler(0f, 90f - (float)(yaw * Mathf.Rad2Deg), 0f);
    }

    public static Vector2 ToGazebo(Vector3 world)
    {
        Vector3 l = Origin.InverseTransformPoint(world);
        return new Vector2(l.x, l.z);
    }

    public static double YawToGazebo(Transform t)
    {
        Vector3 f = Origin.InverseTransformDirection(t.forward);
        return Math.Atan2(f.z, f.x);
    }

    // CSV (lat,lon) を読み、UTM zone 54 (EPSG:32654) に変換して最初の点からの差にする。
    // PathPublisher / PylonControl の LoadCSV と同じ。
    public static List<Vector2> LoadCsvPath(string resourceName)
    {
        var text = Resources.Load<TextAsset>("gazebo_paths/" + resourceName);
        var path = new List<Vector2>();
        if (text == null)
        {
            Debug.LogError($"[GazeboWorld] Resources/gazebo_paths/{resourceName}.csv がありません");
            return path;
        }
        bool first = true;
        double bx = 0, by = 0;
        foreach (var raw in text.text.Split('\n'))
        {
            var line = raw.Trim();
            if (line.Length == 0) continue;
            var cells = line.Split(',');
            if (cells.Length < 2) continue;
            double lat = double.Parse(cells[0], CultureInfo.InvariantCulture);
            double lon = double.Parse(cells[1], CultureInfo.InvariantCulture);
            LatLonToUtm54(lat, lon, out double e, out double n);
            if (first) { bx = e; by = n; first = false; }
            path.Add(new Vector2((float)(e - bx), (float)(n - by)));
        }
        return path;
    }

    // WGS84 -> UTM (中央子午線 141°E, k0=0.9996)。Krüger 級数 (mm 精度)。
    public static void LatLonToUtm54(double latDeg, double lonDeg, out double easting, out double northing)
    {
        const double a = 6378137.0, f = 1.0 / 298.257223563, k0 = 0.9996;
        double n = f / (2 - f);
        double A = a / (1 + n) * (1 + n * n / 4 + n * n * n * n / 64);
        double[] al =
        {
            0,
            n / 2 - 2 * n * n / 3 + 5 * n * n * n / 16,
            13 * n * n / 48 - 3 * n * n * n / 5,
            61 * n * n * n / 240,
        };
        double phi = latDeg * Math.PI / 180, dl = (lonDeg - 141.0) * Math.PI / 180;
        double c = 2 * Math.Sqrt(n) / (1 + n);
        double t = Math.Sinh(Atanh(Math.Sin(phi)) - c * Atanh(c * Math.Sin(phi)));
        double xi = Math.Atan(t / Math.Cos(dl));
        double eta = Atanh(Math.Sin(dl) / Math.Sqrt(1 + t * t));
        double E = eta, N = xi;
        for (int j = 1; j <= 3; j++)
        {
            E += al[j] * Math.Cos(2 * j * xi) * Math.Sinh(2 * j * eta);
            N += al[j] * Math.Sin(2 * j * xi) * Math.Cosh(2 * j * eta);
        }
        easting = 500000 + k0 * A * E;
        northing = k0 * A * N;
    }

    static double Atanh(double x) => 0.5 * Math.Log((1 + x) / (1 - x));

    // Eigen::SplineFitting<Spline<double,2>>::Interpolate(points, degree) と同じ補間
    // (弦長パラメータ + ノット平均) を行い、u = 0..1 を num 等分した点を返す。
    public static List<Vector2> InterpolateSpline(List<Vector2> pts, int degree, int num)
    {
        int n = pts.Count;
        var result = new List<Vector2>();
        if (n <= degree) { result.AddRange(pts); return result; }

        // 弦長パラメータ
        var u = new double[n];
        for (int i = 1; i < n; i++) u[i] = u[i - 1] + (pts[i] - pts[i - 1]).magnitude;
        double total = u[n - 1];
        for (int i = 1; i < n; i++) u[i] /= total;
        u[n - 1] = 1.0;

        // ノット平均
        var knots = new double[n + degree + 1];
        for (int j = 1; j <= n - degree - 1; j++)
        {
            double s = 0;
            for (int k = j; k < j + degree; k++) s += u[k];
            knots[j + degree] = s / degree;
        }
        for (int i = 0; i <= degree; i++) { knots[i] = 0; knots[knots.Length - 1 - i] = 1; }

        // 補間行列を解いて制御点を求める
        var A = new double[n, n];
        A[0, 0] = 1; A[n - 1, n - 1] = 1;
        for (int i = 1; i < n - 1; i++)
        {
            int span = Span(u[i], degree, knots);
            var N = Basis(span, u[i], degree, knots);
            for (int k = 0; k <= degree; k++) A[i, span - degree + k] = N[k];
        }
        var bx = new double[n]; var by = new double[n];
        for (int i = 0; i < n; i++) { bx[i] = pts[i].x; by[i] = pts[i].y; }
        Solve(A, bx, by, n);

        double step = num > 1 ? 1.0 / (num - 1) : 0;
        for (int i = 0; i < num; i++)
        {
            double uu = i * step;
            int span = Span(uu, degree, knots);
            var N = Basis(span, uu, degree, knots);
            double x = 0, y = 0;
            for (int k = 0; k <= degree; k++) { x += N[k] * bx[span - degree + k]; y += N[k] * by[span - degree + k]; }
            result.Add(new Vector2((float)x, (float)y));
        }
        return result;
    }

    // Eigen Spline::Span と同じ
    static int Span(double u, int p, double[] knots)
    {
        if (u <= knots[0]) return p;
        int lo = p - 1, hi = knots.Length - p - 1; // upper_bound の範囲 [lo, hi)
        int pos = hi;
        for (int i = lo; i < hi; i++) { if (knots[i] > u) { pos = i; break; } }
        return pos - 1;
    }

    // NURBS Book A2.2
    static double[] Basis(int span, double u, int p, double[] knots)
    {
        var N = new double[p + 1];
        var left = new double[p + 1];
        var right = new double[p + 1];
        N[0] = 1;
        for (int j = 1; j <= p; j++)
        {
            left[j] = u - knots[span + 1 - j];
            right[j] = knots[span + j] - u;
            double saved = 0;
            for (int r = 0; r < j; r++)
            {
                double den = right[r + 1] + left[j - r];
                double tmp = den != 0 ? N[r] / den : 0;
                N[r] = saved + right[r + 1] * tmp;
                saved = left[j - r] * tmp;
            }
            N[j] = saved;
        }
        return N;
    }

    // 部分ピボット付きガウス消去 (右辺 2 本)
    static void Solve(double[,] A, double[] bx, double[] by, int n)
    {
        for (int c = 0; c < n; c++)
        {
            int piv = c;
            for (int r = c + 1; r < n; r++) if (Math.Abs(A[r, c]) > Math.Abs(A[piv, c])) piv = r;
            if (piv != c)
            {
                for (int k = 0; k < n; k++) { var t = A[c, k]; A[c, k] = A[piv, k]; A[piv, k] = t; }
                (bx[c], bx[piv]) = (bx[piv], bx[c]);
                (by[c], by[piv]) = (by[piv], by[c]);
            }
            for (int r = c + 1; r < n; r++)
            {
                double m = A[r, c] / A[c, c];
                if (m == 0) continue;
                for (int k = c; k < n; k++) A[r, k] -= m * A[c, k];
                bx[r] -= m * bx[c]; by[r] -= m * by[c];
            }
        }
        for (int r = n - 1; r >= 0; r--)
        {
            for (int k = r + 1; k < n; k++) { bx[r] -= A[r, k] * bx[k]; by[r] -= A[r, k] * by[k]; }
            bx[r] /= A[r, r]; by[r] /= A[r, r];
        }
    }

    // Gazebo の <mesh> を Unity に置く。URDF Importer と同じく、.dae のインスタンスを
    // y=+90° 回すと Gazebo のリンク座標 (FLU) に合う (ai_car1 の AIF_body で確認)。
    public static GameObject AddMesh(GameObject prefab, Transform parent, Vector3 localPos, float scale)
    {
        if (prefab == null) return null;
        var go = UnityEngine.Object.Instantiate(prefab, parent);
        go.transform.localPosition = localPos;
        go.transform.localRotation = Quaternion.Euler(0f, 90f, 0f);
        go.transform.localScale = Vector3.one * scale;
        foreach (var c in go.GetComponentsInChildren<Collider>(true)) UnityEngine.Object.Destroy(c);
        return go;
    }

    // Gazebo のリンク内の位置 (x 前, y 左, z 上) -> Unity のローカル位置
    public static Vector3 Flu(float x, float y, float z) => new Vector3(-y, z, x);
}
