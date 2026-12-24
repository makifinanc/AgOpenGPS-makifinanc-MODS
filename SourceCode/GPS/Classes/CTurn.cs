using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;

namespace AgOpenGPS
{
    public partial class CBoundary
    {
        public int turnSelected;
        public double iE = 0, iN = 0;

        public int IsPointInsideTurnArea(vec3 pt)
        {
            if (bndList.Count > 0 && bndList[0].turnLine.IsPointInPolygon(pt))
            {
                for (int i = 1; i < bndList.Count; i++)
                {
                    if (bndList[i].isDriveThru) continue;
                    if (bndList[i].turnLine.IsPointInPolygon(pt))
                    {
                        return i;
                    }
                }
                return 0;
            }
            return -1;
        }

        private static readonly bool dumpTurnLineDebug = false;

        private struct OffPt
        {
            public double e, n, tx, ty;
        }

        public void BuildTurnLines()
        {
            if (bndList.Count == 0)
            {
                return;
            }

            mf.fd.UpdateFieldBoundaryGUIAreas();

            double totalHeadWidth = mf.yt.uturnDistanceFromBoundary;

            for (int j = 0; j < bndList.Count; j++)
            {
                bndList[j].turnLine.Clear();
                if (bndList[j].isDriveThru) continue;
                if (bndList[j].fenceLine.Count < 3) continue;

                List<vec3> pts = OffsetFenceLine(j, totalHeadWidth);
                if (pts.Count < 3) continue;

                bndList[j].turnLine.AddRange(pts);
                bndList[j].CalculateTurnHeadings();

                int cnt = bndList[j].turnLine.Count;
                vec3[] arr = new vec3[cnt];

                for (int s = 0; s < cnt; s++)
                {
                    arr[s] = bndList[j].turnLine[s];
                }

                double delta = 0;
                bndList[j].turnLine.Clear();

                for (int i = 0; i < arr.Length; i++)
                {
                    if (i == 0)
                    {
                        bndList[j].turnLine.Add(arr[i]);
                        continue;
                    }

                    double step = arr[i - 1].heading - arr[i].heading;
                    if (step > Math.PI) step -= glm.twoPI;
                    else if (step < -Math.PI) step += glm.twoPI;

                    delta += step;
                    if (Math.Abs(delta) > 0.005)
                    {
                        bndList[j].turnLine.Add(arr[i]);
                        delta = 0;
                    }
                }

                if (bndList[j].turnLine.Count > 0)
                {
                    vec3 end = new vec3(bndList[j].turnLine[0].easting,
                        bndList[j].turnLine[0].northing, bndList[j].turnLine[0].heading);
                    bndList[j].turnLine.Add(end);
                }
            }

            if (dumpTurnLineDebug) DumpTurnLineDebug(totalHeadWidth);
        }

        private List<vec3> OffsetFenceLine(int b, double d)
        {
            const double step = 1.0;
            const double tol = 0.03;
            const double maxJoin = 3.0;

            List<vec3> fence = bndList[b].fenceLine;
            bool isOuter = (b == 0);
            int cnt = fence.Count;

            List<OffPt> raw = new List<OffPt>(cnt * 3);

            for (int i = 0; i < cnt; i++)
            {
                vec3 pa = fence[i];
                vec3 pb = fence[(i + 1) % cnt];

                double dx = pb.easting - pa.easting;
                double dy = pb.northing - pa.northing;
                double len = Math.Sqrt((dx * dx) + (dy * dy));
                if (len < 1e-6) continue;

                double ux = dx / len;
                double uy = dy / len;
                double nx = -uy;
                double ny = ux;

                int k = Math.Max(1, (int)Math.Ceiling(len / step));
                for (int m = 0; m < k; m++)
                {
                    double f = (double)m / k;
                    OffPt op = new OffPt();
                    op.e = pa.easting + (dx * f) + (nx * d);
                    op.n = pa.northing + (dy * f) + (ny * d);
                    op.tx = ux;
                    op.ty = uy;
                    raw.Add(op);
                }

                double ex = 0, ey = 0, elen = 0;
                for (int q2 = 2; q2 <= cnt; q2++)
                {
                    vec3 pc = fence[(i + q2) % cnt];
                    ex = pc.easting - pb.easting;
                    ey = pc.northing - pb.northing;
                    elen = Math.Sqrt((ex * ex) + (ey * ey));
                    if (elen > 1e-6) break;
                }
                if (elen < 1e-6) continue;
                ex /= elen;
                ey /= elen;

                double theta = Math.Atan2((ux * ey) - (uy * ex), (ux * ex) + (uy * ey));
                if (theta < -0.05)
                {
                    double a1 = Math.Atan2(ny, nx);
                    int steps = (int)Math.Ceiling(-theta / 0.1);
                    for (int s = 0; s < steps; s++)
                    {
                        double phi = theta * s / steps;
                        double cp = Math.Cos(phi);
                        double sp = Math.Sin(phi);
                        OffPt op = new OffPt();
                        op.e = pb.easting + (Math.Cos(a1 + phi) * d);
                        op.n = pb.northing + (Math.Sin(a1 + phi) * d);
                        op.tx = (ux * cp) - (uy * sp);
                        op.ty = (ux * sp) + (uy * cp);
                        raw.Add(op);
                    }
                }
            }

            int total = raw.Count;
            List<int> keep = new List<int>(total);
            for (int i = 0; i < total; i++)
            {
                if (!FarEnoughFromFence(fence, raw[i].e, raw[i].n, d - tol)) continue;
                if (isOuter != bndList[b].fenceLineEar.IsPointInPolygon(new vec3(raw[i].e, raw[i].n, 0))) continue;
                keep.Add(i);
            }

            List<vec3> res = new List<vec3>();
            if (keep.Count < 3) return res;

            for (int q = 0; q < keep.Count; q++)
            {
                int i1 = keep[q];
                int i2 = keep[(q + 1) % keep.Count];
                OffPt p1 = raw[i1];
                res.Add(new vec3(p1.e, p1.n, 0));

                int gap = (((i2 - i1) % total) + total) % total;
                if (gap > 1)
                {
                    OffPt p2 = raw[i2];
                    double den = (p1.tx * p2.ty) - (p1.ty * p2.tx);
                    if (Math.Abs(den) > 0.01)
                    {
                        double wx = p2.e - p1.e;
                        double wy = p2.n - p1.n;
                        double t = ((wx * p2.ty) - (wy * p2.tx)) / den;
                        double s = ((wx * p1.ty) - (wy * p1.tx)) / den;

                        if (t >= -0.5 && t <= maxJoin && s >= -maxJoin && s <= 0.5)
                        {
                            double mx = p1.e + (p1.tx * t);
                            double my = p1.n + (p1.ty * t);

                            if (FarEnoughFromFence(fence, mx, my, d - tol)
                                && isOuter == bndList[b].fenceLineEar.IsPointInPolygon(new vec3(mx, my, 0)))
                            {
                                res.Add(new vec3(mx, my, 0));
                            }
                        }
                    }
                }
            }

            res.Reverse();
            return res;
        }

        private static bool FarEnoughFromFence(List<vec3> fence, double px, double py, double minDist)
        {
            if (minDist <= 0) return true;
            double min2 = minDist * minDist;
            int cnt = fence.Count;

            for (int i = 0; i < cnt; i++)
            {
                vec3 a = fence[i];
                vec3 b = fence[(i + 1) % cnt];

                if ((px < a.easting - minDist && px < b.easting - minDist)
                    || (px > a.easting + minDist && px > b.easting + minDist)
                    || (py < a.northing - minDist && py < b.northing - minDist)
                    || (py > a.northing + minDist && py > b.northing + minDist)) continue;

                double dx = b.easting - a.easting;
                double dy = b.northing - a.northing;
                double l2 = (dx * dx) + (dy * dy);
                double t = l2 > 0 ? (((px - a.easting) * dx) + ((py - a.northing) * dy)) / l2 : 0;
                if (t < 0) t = 0;
                else if (t > 1) t = 1;

                double ex = a.easting + (t * dx) - px;
                double ey = a.northing + (t * dy) - py;
                if ((ex * ex) + (ey * ey) < min2) return false;
            }
            return true;
        }

        private void DumpTurnLineDebug(double d)
        {
            try
            {
                CultureInfo ci = CultureInfo.InvariantCulture;
                string path = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "turnline_debug.csv");
                List<string> lines = new List<string>();
                lines.Add("D," + d.ToString("F3", ci));

                for (int j = 0; j < bndList.Count; j++)
                {
                    for (int i = 0; i < bndList[j].fenceLine.Count; i++)
                    {
                        lines.Add("F" + j + "," + bndList[j].fenceLine[i].easting.ToString("F3", ci) + ","
                            + bndList[j].fenceLine[i].northing.ToString("F3", ci));
                    }
                    for (int i = 0; i < bndList[j].turnLine.Count; i++)
                    {
                        lines.Add("T" + j + "," + bndList[j].turnLine[i].easting.ToString("F3", ci) + ","
                            + bndList[j].turnLine[i].northing.ToString("F3", ci) + ","
                            + bndList[j].turnLine[i].heading.ToString("F4", ci));
                    }
                }
                File.WriteAllLines(path, lines);
            }
            catch (Exception) { }
        }
    }
}