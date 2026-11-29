using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.CompilerServices;

namespace DroneLiDAR
{
    public static class ViewerExporter
    {
        public static void ExportToBinary(List<Point3D> points, string outputPath)
        {
            const int ChunkSize = 65536;
            byte[] buffer = new byte[ChunkSize * 16];
            using var fs = new FileStream(outputPath, FileMode.Create, FileAccess.Write, FileShare.None, 2 * 1024 * 1024);
            int idx = 0;

            while (idx < points.Count)
            {
                int count = Math.Min(ChunkSize, points.Count - idx);
                int offset = 0;
                for (int i = 0; i < count; i++)
                {
                    var pt = points[idx + i];
                    Unsafe.WriteUnaligned(ref buffer[offset], pt.X);
                    Unsafe.WriteUnaligned(ref buffer[offset + 4], pt.Y);
                    Unsafe.WriteUnaligned(ref buffer[offset + 8], pt.Z);
                    buffer[offset + 12] = pt.R;
                    buffer[offset + 13] = pt.G;
                    buffer[offset + 14] = pt.B;
                    buffer[offset + 15] = pt.Classification;
                    offset += 16;
                }
                fs.Write(buffer, 0, offset);
                idx += count;
            }
        }

        public static OctreeMetadata BuildAndExportOctreeLOD(List<Point3D> points, string outputDir, string epochPrefix, int maxPointsPerNode = 60000)
        {
            var meta = new OctreeMetadata();
            if (points == null || points.Count == 0) return meta;

            float minX = float.MaxValue, minY = float.MaxValue, minZ = float.MaxValue;
            float maxX = float.MinValue, maxY = float.MinValue, maxZ = float.MinValue;

            for (int i = 0; i < points.Count; i++)
            {
                var pt = points[i];
                if (pt.X < minX) minX = pt.X; if (pt.X > maxX) maxX = pt.X;
                if (pt.Y < minY) minY = pt.Y; if (pt.Y > maxY) maxY = pt.Y;
                if (pt.Z < minZ) minZ = pt.Z; if (pt.Z > maxZ) maxZ = pt.Z;
            }

            meta.GlobalMin = new[] { minX, minY, minZ };
            meta.GlobalMax = new[] { maxX, maxY, maxZ };

            var rootSample = SampleForViewer(points, maxPointsPerNode);

            string rootBin = $"{epochPrefix}_lod0_root.bin";
            ExportToBinary(rootSample, Path.Combine(outputDir, rootBin));
            meta.Nodes.Add(new OctreeNodeMetadata
            {
                Id = "root",
                BinFile = rootBin,
                Level = 0,
                PointCount = rootSample.Count,
                MinBounds = new[] { minX, minY, minZ },
                MaxBounds = new[] { maxX, maxY, maxZ }
            });

            float midX = (minX + maxX) * 0.5f;
            float midY = (minY + maxY) * 0.5f;
            float midZ = (minZ + maxZ) * 0.5f;

            var octantCounts = new int[8];
            for (int i = 0; i < points.Count; i++)
            {
                var p = points[i];
                int octIdx = (p.X >= midX ? 1 : 0) | ((p.Y >= midY ? 1 : 0) << 1) | ((p.Z >= midZ ? 1 : 0) << 2);
                octantCounts[octIdx]++;
            }

            var octantSamples = new List<Point3D>[8];
            var seenByOctant = new int[8];
            for (int o = 0; o < 8; o++)
            {
                octantSamples[o] = new List<Point3D>(Math.Min(octantCounts[o], maxPointsPerNode));
            }

            for (int i = 0; i < points.Count; i++)
            {
                var point = points[i];
                int octant = (point.X >= midX ? 1 : 0)
                    | ((point.Y >= midY ? 1 : 0) << 1)
                    | ((point.Z >= midZ ? 1 : 0) << 2);
                int sequence = seenByOctant[octant]++;
                double keepRatio = Math.Min(1.0, maxPointsPerNode / (double)octantCounts[octant]);
                if (octantSamples[octant].Count < maxPointsPerNode
                    && KeepViewerSample(point, sequence, keepRatio))
                {
                    octantSamples[octant].Add(point);
                }
            }

            for (int o = 0; o < 8; o++)
            {
                if (octantSamples[o].Count == 0) continue;
                string nodeBin = $"{epochPrefix}_node_{o}.bin";
                ExportToBinary(octantSamples[o], Path.Combine(outputDir, nodeBin));
                meta.Nodes.Add(new OctreeNodeMetadata
                {
                    Id = $"node_{o}",
                    BinFile = nodeBin,
                    Level = 1,
                    PointCount = octantSamples[o].Count,
                    MinBounds = new[] { (o & 1) != 0 ? midX : minX, (o & 2) != 0 ? midY : minY, (o & 4) != 0 ? midZ : minZ },
                    MaxBounds = new[] { (o & 1) != 0 ? maxX : midX, (o & 2) != 0 ? maxY : midY, (o & 4) != 0 ? maxZ : midZ }
                });
            }

            return meta;
        }

        private static List<Point3D> SampleForViewer(List<Point3D> points, int maxPoints)
        {
            int target = Math.Max(1, maxPoints);
            var sample = new List<Point3D>(Math.Min(points.Count, target));
            double keepRatio = Math.Min(1.0, target / (double)points.Count);
            for (int i = 0; i < points.Count && sample.Count < target; i++)
            {
                if (KeepViewerSample(points[i], i, keepRatio)) sample.Add(points[i]);
            }
            return sample;
        }

        private static bool KeepViewerSample(Point3D point, int sequence, double keepRatio)
        {
            if (keepRatio >= 1.0) return true;
            unchecked
            {
                uint hash = 2166136261;
                hash = (hash ^ (uint)MathF.Round(point.X * 1000)) * 16777619;
                hash = (hash ^ (uint)MathF.Round(point.Y * 1000)) * 16777619;
                hash = (hash ^ (uint)MathF.Round(point.Z * 1000)) * 16777619;
                hash = (hash ^ (uint)sequence) * 16777619;
                return hash / (double)uint.MaxValue < keepRatio;
            }
        }
    }

    public static partial class LidarPipeline
    {
        public static void ExportToBinary(List<Point3D> points, string outputPath) =>
            ViewerExporter.ExportToBinary(points, outputPath);

        public static OctreeMetadata BuildAndExportOctreeLOD(List<Point3D> points, string outputDir, string epochPrefix, int maxPointsPerNode = 60000) =>
            ViewerExporter.BuildAndExportOctreeLOD(points, outputDir, epochPrefix, maxPointsPerNode);
    }
}