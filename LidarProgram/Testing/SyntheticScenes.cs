using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using LidarRunner;

namespace DroneLiDAR
{
    public static class SyntheticScenes
    {
        public static void GenerateEpochs(ProjectWorkspace workspace, SceneType sceneType, int stages)
        {
            string inputDirectory = workspace.GetInputDirectory();
            foreach (var f in Directory.GetFiles(inputDirectory, "epoch_*.las"))
                ProjectWorkspace.TryDelete(f);
            workspace.ResetProjectState();

            Console.WriteLine("\n[1] Полёт 0: базисный скан (нулевой горизонт, техника в кадре)...");
            GenerateLas(Path.Combine(inputDirectory, "epoch_0_base.las"), sceneType, 0.0f, true);

            for (int i = 1; i <= stages; i++)
            {
                float frac = (float)i / stages;
                Console.WriteLine($"[{i + 1}] Полёт {i}: замер динамики {i}/{stages} ({frac * 100:F0}%)...");
                GenerateLas(Path.Combine(inputDirectory, $"epoch_{i}_stage_{i}.las"), sceneType, frac, true);
            }
        }

        public static void GenerateLas(string lasPath, SceneType sceneType, float stageFraction, bool includeMachinery)
        {
            var points = new List<Point3D>(600000);

            switch (sceneType)
            {
                case SceneType.Quarry:
                    GenerateQuarryPoints(points, stageFraction);
                    AddSparseVegetation(points);
                    if (includeMachinery) AddQuarryMachinery(points);
                    break;
                case SceneType.Warehouse:
                    GenerateWarehousePoints(points, stageFraction);
                    if (includeMachinery) AddWarehouseMachinery(points);
                    break;
                case SceneType.Crater:
                    GenerateCraterPoints(points, stageFraction);
                    if (includeMachinery) AddCraterMachinery(points);
                    break;
            }

            WriteLas14File(lasPath, points);
        }

        private static void GenerateQuarryPoints(List<Point3D> points, float digFraction)
        {
            float step = 0.06f;
            var rng = new Random(17);
            for (float x = -15.0f; x <= 15.0f; x += step)
            {
                for (float y = -15.0f; y <= 15.0f; y += step)
                {
                    float px = x + ((float)rng.NextDouble() - 0.5f) * step * 0.70f;
                    float py = y + ((float)rng.NextDouble() - 0.5f) * step * 0.70f;
                    float r = MathF.Sqrt(px * px + py * py);
                    float baseZ = (px * 0.04f) + (py * 0.03f);
                    float z = baseZ;

                    if (r < 10.0f) z += 4.5f * MathF.Cos(r * MathF.PI / 20.0f);

                    if (digFraction > 0.0f)
                    {
                        float pitDist = MathF.Sqrt((px - 1.5f) * (px - 1.5f) + (py + 1.0f) * (py + 1.0f));
                        float pitRadius = 6.0f * digFraction + 1.0f;
                        if (pitDist < pitRadius)
                        {
                            float digDepth = (4.0f * digFraction) * MathF.Cos(pitDist * MathF.PI / (pitRadius * 2.0f));
                            z -= digDepth;
                            if (z < baseZ + 0.15f) z = baseZ + 0.15f;
                        }
                    }

                    z += (MathF.Sin(px * 2.0f) * MathF.Cos(py * 2.0f)) * 0.03f;
                    z += ((float)rng.NextDouble() - 0.5f) * 0.04f;

                    byte rC = (byte)(r < 10.0f ? 180 : 120);
                    byte gC = (byte)(r < 10.0f ? 150 : 110);
                    byte bC = (byte)(r < 10.0f ? 100 : 90);
                    points.Add(new Point3D(px, py, z, rC, gC, bC, classification: Point3D.ClassGround, returnInfo: 0x11));
                }
            }
        }

        private static void GenerateWarehousePoints(List<Point3D> points, float pickupFraction)
        {
            float step = 0.06f;
            var rng = new Random(21);
            for (float x = -14.0f; x <= 14.0f; x += step)
            {
                for (float y = -14.0f; y <= 14.0f; y += step)
                {
                    float px = x + ((float)rng.NextDouble() - 0.5f) * step * 0.70f;
                    float py = y + ((float)rng.NextDouble() - 0.5f) * step * 0.70f;
                    points.Add(new Point3D(px, py, ((float)rng.NextDouble() - 0.5f) * 0.02f, 160, 165, 175, Point3D.ClassGround, 0x11));
                }
            }

            AddSolidBox(points, -8.5f, 10.0f, 0.02f, 8.0f, 4.0f, 3.8f,
                115, 135, 155, Point3D.ClassBuilding);
            AddSolidBox(points, 6.5f, 10.0f, 0.02f, 8.0f, 4.0f, 4.5f,
                125, 145, 165, Point3D.ClassBuilding);

            for (int row = 0; row < 3; row++)
            {
                float rowY = -6.0f + row * 6.0f;
                for (int stack = 0; stack < 4; stack++)
                {
                    float stackX = -7.5f + stack * 5.0f;
                    float reduction = 0.55f + 0.08f * ((row + stack) % 3);
                    float height = 2.8f * (1.0f - pickupFraction * reduction);
                    if (height < 0.20f) continue;

                    byte red = (byte)(145 + row * 12);
                    byte green = (byte)(112 + stack * 7);
                    byte blue = (byte)(90 + row * 6);
                    AddSolidBox(points, stackX, rowY, 0.02f, 3.2f, 2.6f, height,
                        red, green, blue, Point3D.ClassMaterial);
                }
            }
        }

        private static void GenerateCraterPoints(List<Point3D> points, float digFraction)
        {
            float step = 0.06f;
            var rng = new Random(29);
            for (float x = -15.0f; x <= 15.0f; x += step)
            {
                for (float y = -15.0f; y <= 15.0f; y += step)
                {
                    float px = x + ((float)rng.NextDouble() - 0.5f) * step * 0.70f;
                    float py = y + ((float)rng.NextDouble() - 0.5f) * step * 0.70f;
                    float r = MathF.Sqrt(px * px + py * py);
                    float z = 3.5f;
                    float craterOuterR = 11.0f;

                    if (r < craterOuterR)
                    {
                        float targetDepth = 6.5f * (0.25f + 0.75f * digFraction);
                        z -= targetDepth * MathF.Cos(r * MathF.PI / (craterOuterR * 2.0f));
                        z += MathF.Sin(r * 3.0f) * 0.12f;
                    }
                    z += ((float)rng.NextDouble() - 0.5f) * 0.03f;

                    byte rC = (byte)(r >= craterOuterR ? 110 : (z < 0 ? 150 : 90));
                    byte gC = (byte)(r >= craterOuterR ? 130 : (z < 0 ? 115 : 80));
                    byte bC = (byte)(r >= craterOuterR ? 85 : (z < 0 ? 80 : 70));
                    points.Add(new Point3D(px, py, z, rC, gC, bC, Point3D.ClassGround, 0x11));
                }
            }
        }

        private static void AddSparseVegetation(List<Point3D> points)
        {
            var rng = new Random(42);
            float[][] trees =
            {
                new[] { 12.2f, 12.0f },
                new[] { -12.4f, 11.6f },
                new[] { 12.0f, -12.2f },
                new[] { -13.0f, -11.4f }
            };

            foreach (var t in trees)
            {
                float cx = t[0], cy = t[1];
                for (int i = 0; i < 90; i++)
                {
                    float a = (float)(rng.NextDouble() * Math.PI * 2);
                    float rad = (float)rng.NextDouble() * 1.15f;
                    float x = cx + MathF.Cos(a) * rad;
                    float y = cy + MathF.Sin(a) * rad;
                    float zTop = 4.8f + (float)rng.NextDouble() * 2.2f;
                    points.Add(new Point3D(x, y, zTop, 45, 130, 55, 1, 0x21));
                    points.Add(new Point3D(x, y, 0.15f + (float)rng.NextDouble() * 0.1f, 90, 95, 70, 1, 0x22));
                }
            }
        }

        private static void AddQuarryMachinery(List<Point3D> points)
        {
            AddSolidBox(points, -6.5f, -5.5f, 1.2f, 3.8f, 2.8f, 2.0f, 245, 175, 15, Point3D.ClassMachinery);
            AddSolidBox(points, -6.5f, -5.5f, 0.2f, 4.0f, 3.0f, 1.0f, 45, 45, 45, Point3D.ClassMachinery);
            AddSolidBox(points, -5.5f, -4.7f, 3.2f, 1.4f, 1.3f, 1.5f, 50, 180, 230, Point3D.ClassMachinery);

            for (float t = 0; t <= 1.0f; t += 0.03f)
            {
                float bx = -4.5f + t * 3.5f;
                float by = -5.5f + t * 1.5f;
                float bz = 2.5f + MathF.Sin(t * MathF.PI) * 3.0f;
                AddSolidBox(points, bx, by, bz, 0.45f, 0.45f, 0.45f, 245, 175, 15, Point3D.ClassMachinery);
            }
        }

        private static void AddWarehouseMachinery(List<Point3D> points)
        {
            AddSolidBox(points, 10.5f, -10.5f, 0.2f, 3.6f, 2.4f, 2.2f, 255, 190, 0, Point3D.ClassMachinery);
        }

        private static void AddCraterMachinery(List<Point3D> points)
        {
            AddSolidBox(points, -8.5f, 4.5f, 3.6f, 3.5f, 2.4f, 1.8f, 220, 90, 20, Point3D.ClassMachinery);
        }

        private static void AddSolidBox(List<Point3D> points, float cx, float cy, float cz,
                                        float sizeX, float sizeY, float sizeZ,
                                        byte r, byte g, byte b, byte classification)
        {
            float step = 0.07f;
            float hx = sizeX / 2.0f;
            float hy = sizeY / 2.0f;

            for (float x = cx - hx; x <= cx + hx; x += step)
            {
                for (float y = cy - hy; y <= cy + hy; y += step)
                {
                    for (float z = cz; z <= cz + sizeZ; z += step)
                    {
                        bool isEdge = (MathF.Abs(x - (cx - hx)) < step || MathF.Abs(x - (cx + hx)) < step ||
                                       MathF.Abs(y - (cy - hy)) < step || MathF.Abs(y - (cy + hy)) < step ||
                                       MathF.Abs(z - cz) < step || MathF.Abs(z - (cz + sizeZ)) < step);
                        if (isEdge)
                            points.Add(new Point3D(x, y, z, r, g, b, classification, 0x11));
                    }
                }
            }
        }

        public static void WriteLas14File(string lasPath, List<Point3D> points)
        {
            uint totalPoints = (uint)points.Count;
            double scale = 0.001;
            double geoShiftX = 5432000.0;
            double geoShiftY = 3210000.0;
            double geoShiftZ = 150.0;
            byte[] wktBytes = Encoding.UTF8.GetBytes(
                "LOCAL_CS[\"SYNTHETIC_LOCAL_METRES\",LOCAL_DATUM[\"SYNTHETIC\",0],UNIT[\"metre\",1.0]]\0");
            uint pointDataOffset = checked((uint)(375 + 54 + wktBytes.Length));
            ulong[] returnCounts = new ulong[15];
            for (int i = 0; i < points.Count; i++)
            {
                int returnIndex = Math.Clamp(points[i].ReturnNumber, (byte)1, (byte)15) - 1;
                returnCounts[returnIndex]++;
            }

            double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
            double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
            for (int i = 0; i < points.Count; i++)
            {
                double x = points[i].X + geoShiftX;
                double y = points[i].Y + geoShiftY;
                double z = points[i].Z + geoShiftZ;
                if (x < minX) minX = x; if (x > maxX) maxX = x;
                if (y < minY) minY = y; if (y > maxY) maxY = y;
                if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
            }

            using var fs = new FileStream(lasPath, FileMode.Create, FileAccess.Write, FileShare.None, 2 * 1024 * 1024);
            using var bw = new BinaryWriter(fs);

            bw.Write(new byte[] { (byte)'L', (byte)'A', (byte)'S', (byte)'F' });
            bw.Write((ushort)0); bw.Write((ushort)17); bw.Write(new byte[16]);
            bw.Write((byte)1); bw.Write((byte)4);
            bw.Write(PadAscii("SYNTHETIC TEST DATA", 32));
            bw.Write(PadAscii("DroneLiDAR", 32));
            bw.Write((ushort)(DateTime.UtcNow.DayOfYear));
            bw.Write((ushort)DateTime.UtcNow.Year);
            bw.Write((ushort)375);
            bw.Write(pointDataOffset);
            bw.Write((uint)1);
            bw.Write((byte)7);
            bw.Write((ushort)36);
            bw.Write((uint)0);
            bw.Write(new byte[20]);
            bw.Write(scale); bw.Write(scale); bw.Write(scale);
            bw.Write(geoShiftX); bw.Write(geoShiftY); bw.Write(geoShiftZ);
            bw.Write(maxX); bw.Write(minX);
            bw.Write(maxY); bw.Write(minY);
            bw.Write(maxZ); bw.Write(minZ);
            bw.Write((ulong)0);
            bw.Write((ulong)0);
            bw.Write((uint)0);
            bw.Write((ulong)totalPoints);
            for (int k = 0; k < 15; k++) bw.Write(returnCounts[k]);

            bw.Write((ushort)0);
            bw.Write(PadAscii("LASF_Projection", 16));
            bw.Write((ushort)2112);
            bw.Write((ushort)wktBytes.Length);
            bw.Write(PadAscii("Synthetic local CRS WKT", 32));
            bw.Write(wktBytes);

            for (int i = 0; i < points.Count; i++)
            {
                var pt = points[i];
                bw.Write((int)Math.Round(pt.X / scale));
                bw.Write((int)Math.Round(pt.Y / scale));
                bw.Write((int)Math.Round(pt.Z / scale));
                bw.Write((ushort)1400);
                bw.Write(pt.ReturnInfo);
                bw.Write((byte)0);
                bw.Write(pt.Classification);
                bw.Write((byte)0);
                bw.Write((short)0);
                bw.Write((ushort)0);
                bw.Write(1_000_000.0 + i * 0.0002);
                bw.Write((ushort)(pt.R << 8));
                bw.Write((ushort)(pt.G << 8));
                bw.Write((ushort)(pt.B << 8));
            }
        }

        public static byte[] PadAscii(string text, int length)
        {
            var buf = new byte[length];
            byte[] src = Encoding.ASCII.GetBytes(text);
            Array.Copy(src, buf, Math.Min(src.Length, length));
            return buf;
        }
    }
}