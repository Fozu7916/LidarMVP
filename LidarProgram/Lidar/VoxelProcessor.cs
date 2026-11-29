using System;
using System.Collections.Generic;
using System.Threading.Tasks;

namespace DroneLiDAR
{
    public static class VoxelProcessor
    {
        private readonly struct VoxelKey : IComparable<VoxelKey>
        {
            public readonly int X;
            public readonly int Y;
            public readonly int Z;
            public readonly int Index;

            public VoxelKey(int x, int y, int z, int index)
            {
                X = x;
                Y = y;
                Z = z;
                Index = index;
            }

            public int CompareTo(VoxelKey other)
            {
                int cmp = X.CompareTo(other.X);
                if (cmp != 0) return cmp;
                cmp = Y.CompareTo(other.Y);
                return cmp != 0 ? cmp : Z.CompareTo(other.Z);
            }
        }

        private struct VoxelAccumulator
        {
            private double sx, sy, sz;
            private long sr, sg, sb;
            private byte selectedClass;
            private byte returnInfo;
            private int selectedPriority;
            public int Count { get; private set; }

            public void Add(Point3D point)
            {
                sx += point.X; sy += point.Y; sz += point.Z;
                sr += point.R; sg += point.G; sb += point.B;
                int priority = Point3D.ClassPriority(point.Classification);
                if (Count == 0 || priority > selectedPriority)
                {
                    selectedPriority = priority;
                    selectedClass = point.Classification;
                    returnInfo = point.ReturnInfo;
                }
                Count++;
            }

            public Point3D ToPoint()
            {
                if (Count <= 0) throw new InvalidOperationException("Пустой воксель.");
                return new Point3D(
                    (float)(sx / Count),
                    (float)(sy / Count),
                    (float)(sz / Count),
                    (byte)(sr / Count),
                    (byte)(sg / Count),
                    (byte)(sb / Count),
                    selectedClass,
                    returnInfo);
            }
        }

        private static VoxelKey[] BuildSortedVoxelKeys(List<Point3D> points, float leafSize)
        {
            double invLeaf = 1.0 / leafSize;
            int count = points.Count;
            var items = new VoxelKey[count];

            Parallel.For(0, count, i =>
            {
                Point3D pt = points[i];
                items[i] = new VoxelKey(
                    (int)Math.Floor(pt.X * invLeaf),
                    (int)Math.Floor(pt.Y * invLeaf),
                    (int)Math.Floor(pt.Z * invLeaf),
                    i);
            });

            Array.Sort(items);
            return items;
        }

        private static int FindVoxelGroupEnd(VoxelKey[] items, int start)
        {
            int end = start + 1;
            VoxelKey first = items[start];
            while (end < items.Length
                && items[end].X == first.X
                && items[end].Y == first.Y
                && items[end].Z == first.Z)
            {
                end++;
            }
            return end;
        }

        private static int CountDistinctVoxels(VoxelKey[] items)
        {
            int voxelCount = 1;
            for (int i = 1; i < items.Length; i++)
            {
                if (items[i].X != items[i - 1].X
                    || items[i].Y != items[i - 1].Y
                    || items[i].Z != items[i - 1].Z)
                {
                    voxelCount++;
                }
            }
            return voxelCount;
        }

        private static bool IsVegetationClass(byte classification) =>
            classification == Point3D.ClassLowVeg
            || classification == Point3D.ClassMediumVeg
            || classification == Point3D.ClassHighVeg;

        public static List<Point3D> VoxelFilter(List<Point3D> points, float leafSize)
        {
            if (leafSize <= 0.0f || points.Count == 0) return points;

            VoxelKey[] items = BuildSortedVoxelKeys(points, leafSize);
            int count = items.Length;
            var result = new List<Point3D>(count / 2);

            int start = 0;
            while (start < count)
            {
                int end = FindVoxelGroupEnd(items, start);
                var accumulator = new VoxelAccumulator();
                for (int i = start; i < end; i++)
                {
                    accumulator.Add(points[items[i].Index]);
                }
                result.Add(accumulator.ToPoint());
                start = end;
            }

            return result;
        }

        public static (
            List<Point3D> Raw,
            List<Point3D> Clean,
            List<Point3D> Analysis,
            int MachineryRemoved,
            int VegetationRemoved) VoxelizeForPipeline(List<Point3D> points, float leafSize)
        {
            if (leafSize <= 0.0f)
                throw new ArgumentOutOfRangeException(nameof(leafSize));
            if (points.Count == 0)
                return (new List<Point3D>(), new List<Point3D>(), new List<Point3D>(), 0, 0);

            VoxelKey[] items = BuildSortedVoxelKeys(points, leafSize);
            int count = items.Length;
            int voxelCount = CountDistinctVoxels(items);

            var raw = new List<Point3D>(voxelCount);
            var clean = new List<Point3D>(voxelCount);
            var analysis = new List<Point3D>(voxelCount);
            int machinery = 0;
            int vegetation = 0;

            int start = 0;
            while (start < count)
            {
                int end = FindVoxelGroupEnd(items, start);
                var rawAccumulator = new VoxelAccumulator();
                var cleanAccumulator = new VoxelAccumulator();
                var analysisAccumulator = new VoxelAccumulator();

                for (int i = start; i < end; i++)
                {
                    Point3D point = points[items[i].Index];
                    rawAccumulator.Add(point);

                    if (point.Classification == Point3D.ClassMachinery)
                    {
                        machinery++;
                    }
                    else if (IsVegetationClass(point.Classification))
                    {
                        vegetation++;
                    }

                    if (!Point3D.IsRemovedFromCleanView(point.Classification))
                        cleanAccumulator.Add(point);
                    if (!Point3D.IsExcludedFromDem(point.Classification))
                        analysisAccumulator.Add(point);
                }

                raw.Add(rawAccumulator.ToPoint());
                if (cleanAccumulator.Count > 0) clean.Add(cleanAccumulator.ToPoint());
                if (analysisAccumulator.Count > 0) analysis.Add(analysisAccumulator.ToPoint());
                start = end;
            }

            return (raw, clean, analysis, machinery, vegetation);
        }
    }

    public static partial class LidarPipeline
    {
        public static List<Point3D> VoxelFilter(List<Point3D> points, float leafSize) =>
            VoxelProcessor.VoxelFilter(points, leafSize);

        public static (
            List<Point3D> Raw,
            List<Point3D> Clean,
            List<Point3D> Analysis,
            int MachineryRemoved,
            int VegetationRemoved) VoxelizeForPipeline(List<Point3D> points, float leafSize) =>
            VoxelProcessor.VoxelizeForPipeline(points, leafSize);
    }
}