using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Text.Json;

namespace DroneLiDAR
{
    public sealed class ProjectConfig
    {
        public double OriginX { get; set; } = 0.0;
        public double OriginY { get; set; } = 0.0;
        public double OriginZ { get; set; } = 0.0;
        public bool IsInitialized { get; set; } = false;
        public string CoordinateSystemInfo { get; set; } = "МСК / локальный сдвиг от базиса первого скана";
        public float MaterialDensity { get; set; } = 1.65f;
        public float BulkingFactor { get; set; } = 1.20f;
        public string SensorInfo { get; set; } = "БПЛА с RTK + LiDAR-сенсор";
        public string CoordinateSystemWkt { get; set; } = string.Empty;
        public bool IsSynthetic { get; set; }

        public ProjectConfig Clone() => new ProjectConfig
        {
            OriginX = OriginX,
            OriginY = OriginY,
            OriginZ = OriginZ,
            IsInitialized = IsInitialized,
            CoordinateSystemInfo = CoordinateSystemInfo,
            MaterialDensity = MaterialDensity,
            BulkingFactor = BulkingFactor,
            SensorInfo = SensorInfo,
            CoordinateSystemWkt = CoordinateSystemWkt,
            IsSynthetic = IsSynthetic
        };

        public static ProjectConfig LoadOrCreate(string directory)
        {
            string path = Path.Combine(directory, "project.json");
            if (File.Exists(path))
            {
                try
                {
                    var cfg = JsonSerializer.Deserialize<ProjectConfig>(File.ReadAllText(path));
                    if (cfg == null) throw new JsonException("Пустой JSON.");
                    cfg.Validate();
                    return cfg;
                }
                catch (Exception ex) when (ex is JsonException
                    || ex is InvalidDataException
                    || ex is IOException
                    || ex is UnauthorizedAccessException)
                {
                    throw new InvalidDataException(
                        $"Не удалось прочитать параметры проекта {path}: {ex.Message}",
                        ex);
                }
            }
            return new ProjectConfig();
        }

        public void Save(string directory)
        {
            Validate();
            Directory.CreateDirectory(directory);
            string path = Path.Combine(directory, "project.json");
            string temporaryPath = path + ".tmp";
            File.WriteAllText(temporaryPath, JsonSerializer.Serialize(this, new JsonSerializerOptions { WriteIndented = true }));
            File.Move(temporaryPath, path, true);
        }

        private void Validate()
        {
            if (!double.IsFinite(OriginX) || !double.IsFinite(OriginY) || !double.IsFinite(OriginZ))
                throw new InvalidDataException("Origin проекта содержит нечисловые координаты.");
            if (!float.IsFinite(MaterialDensity) || MaterialDensity <= 0)
                throw new InvalidDataException("Плотность материала должна быть положительной.");
            if (!float.IsFinite(BulkingFactor) || BulkingFactor < 1.0f)
                throw new InvalidDataException("Коэффициент разрыхления должен быть не меньше 1.");
        }
    }

    [StructLayout(LayoutKind.Sequential, Pack = 1)]
    public readonly struct Point3D
    {
        public readonly float X;
        public readonly float Y;
        public readonly float Z;
        public readonly byte R;
        public readonly byte G;
        public readonly byte B;
        public readonly byte Classification;
        public readonly byte ReturnInfo;

        public const byte ClassUnclassified = 1;
        public const byte ClassGround = 2;
        public const byte ClassLowVeg = 3;
        public const byte ClassMediumVeg = 4;
        public const byte ClassHighVeg = 5;
        public const byte ClassBuilding = 6;
        public const byte ClassNoise = 7;
        public const byte ClassWater = 9;
        public const byte ClassOverlap = 12;
        public const byte ClassBridge = 17;
        public const byte ClassHighNoise = 18;
        public const byte ClassMachinery = 64;
        public const byte ClassMaterial = 65;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public Point3D(float x, float y, float z, byte r, byte g, byte b, byte classification = 1, byte returnInfo = 0x11)
        {
            X = x; Y = y; Z = z; R = r; G = g; B = b; Classification = classification; ReturnInfo = returnInfo;
        }

        public byte ReturnNumber => (byte)(ReturnInfo & 0x0F);
        public byte NumberOfReturns => (byte)((ReturnInfo >> 4) & 0x0F);
        public bool IsLastReturn => NumberOfReturns <= 1 || ReturnNumber >= NumberOfReturns;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool IsVegetationClass(byte classification) =>
            classification == ClassLowVeg
            || classification == ClassMediumVeg
            || classification == ClassHighVeg;

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool IsExcludedFromDem(byte classification)
        {
            return classification != 0
                && classification != ClassUnclassified
                && classification != ClassGround
                && classification != ClassMaterial;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public static bool IsRemovedFromCleanView(byte classification)
        {
            return IsVegetationClass(classification)
                || classification == ClassNoise
                || classification == ClassHighNoise
                || classification == ClassOverlap
                || classification == ClassMachinery;
        }

        public static int ClassPriority(byte classification)
        {
            if (classification == ClassMachinery) return 100;
            if (classification == ClassNoise || classification == ClassHighNoise) return 90;
            if (classification == ClassBuilding || classification == ClassBridge) return 80;
            if (IsVegetationClass(classification)) return 70;
            if (classification == ClassWater) return 60;
            if (classification == ClassMaterial) return 50;
            if (classification == ClassGround) return 40;
            return 10;
        }
    }

    public sealed class LasFileMetadata
    {
        public string FileName { get; set; } = string.Empty;
        public string SourceFormat { get; set; } = string.Empty;
        public bool IsCompressed { get; set; }
        public string Version { get; set; } = string.Empty;
        public byte PointFormat { get; set; }
        public ushort PointRecordLength { get; set; }
        public long DeclaredPointCount { get; set; }
        public long LoadedPointCount { get; set; }
        public bool HasRgb { get; set; }
        public string CoordinateSystemWkt { get; set; } = string.Empty;
        public bool IsSynthetic { get; set; }
    }

    public sealed class ScanLoadResult
    {
        public List<Point3D> Points { get; init; } = new List<Point3D>();
        public LasFileMetadata Metadata { get; init; } = new LasFileMetadata();
        public ProjectConfig Project { get; init; } = new ProjectConfig();
    }

    public sealed class OctreeNodeMetadata
    {
        public string Id { get; set; } = string.Empty;
        public string BinFile { get; set; } = string.Empty;
        public float[] MinBounds { get; set; } = new float[3];
        public float[] MaxBounds { get; set; } = new float[3];
        public int PointCount { get; set; }
        public int Level { get; set; }
    }

    public sealed class OctreeMetadata
    {
        public float[] GlobalMin { get; set; } = new float[3];
        public float[] GlobalMax { get; set; } = new float[3];
        public List<OctreeNodeMetadata> Nodes { get; set; } = new List<OctreeNodeMetadata>();
    }
}
