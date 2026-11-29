using System;
using System.Buffers.Binary;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using System.Text.Json;
using Altemiq.IO.Las;
using LidarRunner;

namespace DroneLiDAR
{
    public static class RegressionTests
    {
        public static int RunSelfTest(ProjectWorkspace workspace)
        {
            string rootDir = Path.Combine(Path.GetTempPath(), "dronelidar_selftest_" + Guid.NewGuid().ToString("N")[..8]);
            Directory.CreateDirectory(rootDir);
            string previousDir = workspace.WorkDirectory;
            string? previousActiveResults = workspace.ActiveResultsDirectory;
            float previousVoxel = workspace.VoxelStep;
            SceneType previousScene = workspace.SelectedScene;
            workspace.VoxelStep = 0.08f;

            try
            {
                Console.WriteLine("=== SELFTEST DroneLiDAR: все сцены ===");
                RunMathematicalRegressionTests(rootDir);
                RunLasReaderFixtures(rootDir);
                RunLazReaderFixture(rootDir);

                foreach (SceneType scene in Enum.GetValues<SceneType>())
                {
                    string dir = Path.Combine(rootDir, scene.ToString());
                    Directory.CreateDirectory(dir);
                    workspace.SetProjectDirectory(dir);
                    workspace.SelectedScene = scene;

                    Console.WriteLine($"\n=== СЦЕНА: {ProjectWorkspace.SceneLabel(scene)} ===");
                    SyntheticScenes.GenerateEpochs(workspace, scene, 3);
                    var files = workspace.ScanInputFiles().files;
                    if (files.Count != 4)
                        throw new InvalidOperationException($"{scene}: ожидалось 4 LAS, получено {files.Count}");

                    var reloadResult = PointCloudLoader.Load(files[0], dir, new ProjectConfig());
                    var reload = reloadResult.Points;
                    if (reload.Count < 10000)
                        throw new InvalidOperationException($"{scene}: LAS roundtrip содержит только {reload.Count} точек");
                    if (!reloadResult.Metadata.IsSynthetic
                        || string.IsNullOrWhiteSpace(reloadResult.Metadata.CoordinateSystemWkt))
                    {
                        throw new InvalidOperationException($"{scene}: synthetic/CRS metadata LAS не прочитаны.");
                    }

                    int sourceMachinery = 0;
                    int elevatedStoragePoints = 0;
                    for (int i = 0; i < reload.Count; i++)
                    {
                        if (reload[i].Classification == Point3D.ClassMachinery) sourceMachinery++;
                        if (scene == SceneType.Warehouse
                            && reload[i].Classification == Point3D.ClassMaterial
                            && reload[i].Z > 0.50f)
                        {
                            elevatedStoragePoints++;
                        }
                    }
                    if (sourceMachinery == 0)
                        throw new InvalidOperationException($"{scene}: генератор не создал маркированную технику");
                    if (scene == SceneType.Warehouse && elevatedStoragePoints < 10000)
                        throw new InvalidOperationException("Warehouse: прямоугольные штабеля не сформированы");

                    var unclassified = new List<Point3D>(reload.Count);
                    for (int i = 0; i < reload.Count; i++)
                    {
                        var pt = reload[i];
                        unclassified.Add(new Point3D(
                            pt.X, pt.Y, pt.Z, pt.R, pt.G, pt.B,
                            Point3D.ClassUnclassified, pt.ReturnInfo));
                    }
                    var inferred = MathApparatus.ClassifyGroundAndObjects(
                        unclassified, gridCellSize: 0.5f, heightThreshold: 0.25f);
                    int machineryDetected = 0;
                    int machineryFalsePositive = 0;
                    for (int i = 0; i < inferred.Count; i++)
                    {
                        if (inferred[i].Classification != Point3D.ClassMachinery) continue;
                        if (reload[i].Classification == Point3D.ClassMachinery)
                            machineryDetected++;
                        else
                            machineryFalsePositive++;
                    }
                    double machineryRecall = machineryDetected / (double)sourceMachinery;
                    double machineryFalsePositiveRate = machineryFalsePositive
                        / (double)Math.Max(1, reload.Count - sourceMachinery);
                    if (machineryRecall < 0.25)
                        throw new InvalidOperationException(
                            $"{scene}: распознано только {machineryRecall:P1} немаркированной техники");
                    if (machineryFalsePositiveRate > 0.01)
                        throw new InvalidOperationException(
                            $"{scene}: ложная классификация техники {machineryFalsePositiveRate:P2}");

                    if (scene == SceneType.Quarry)
                    {
                        PipelineRunner.Run(workspace, new List<string> { files[0] }, singleScanPreview: true, quietMode: true);
                        string previewDir = workspace.ActiveResultsDirectory
                            ?? throw new InvalidOperationException("Одиночный предпросмотр не зарегистрировал результат.");
                        using var previewDoc = JsonDocument.Parse(
                            File.ReadAllText(Path.Combine(previewDir, "meta.json")));
                        JsonElement previewEpoch = previewDoc.RootElement.GetProperty("Epochs")[0];
                        if (previewDoc.RootElement.GetProperty("RunMode").GetString() != "SINGLE_SCAN_PREVIEW"
                            || previewDoc.RootElement.GetProperty("Epochs").GetArrayLength() != 1
                            || previewEpoch.GetProperty("SourcePointCount").GetInt32()
                                != previewEpoch.GetProperty("Views")[0].GetProperty("PointCount").GetInt32()
                            || File.Exists(Path.Combine(previewDir, "project.json"))
                            || File.Exists(Path.Combine(previewDir, "boundary.json"))
                            || !File.ReadAllText(Path.Combine(previewDir, "report.html")).Contains(
                                "ВИЗУАЛЬНАЯ ПРОВЕРКА ОДИНОЧНОГО", StringComparison.Ordinal))
                        {
                            throw new InvalidOperationException("Режим одиночного RAW/CLEAN-предпросмотра сформирован неверно.");
                        }
                        workspace.ActiveResultsDirectory = null;
                    }

                    PipelineRunner.Run(workspace, files, quietMode: true);

                    string resultDir = workspace.ActiveResultsDirectory
                        ?? throw new InvalidOperationException($"{scene}: каталог результата не зарегистрирован");
                    if (!Path.GetDirectoryName(resultDir)!.Equals(
                        Path.Combine(dir, "results"), StringComparison.OrdinalIgnoreCase))
                    {
                        throw new InvalidOperationException($"{scene}: результат записан вне results/<RunId>");
                    }
                    string metaPath = Path.Combine(resultDir, "meta.json");
                    string reportPath = Path.Combine(resultDir, "report.html");
                    string manifestPath = Path.Combine(resultDir, "manifest.json");
                    if (!File.Exists(metaPath) || !File.Exists(reportPath) || !File.Exists(manifestPath))
                        throw new InvalidOperationException($"{scene}: нет meta.json, report.html или manifest.json");
                    if (!File.Exists(Path.Combine(dir, "results", "latest.json")))
                        throw new InvalidOperationException($"{scene}: нет указателя results/latest.json");
                    if (Directory.GetFiles(dir, "*.bin").Length != 0
                        || File.Exists(Path.Combine(dir, "meta.json"))
                        || File.Exists(Path.Combine(dir, "report.html")))
                    {
                        throw new InvalidOperationException($"{scene}: результаты загрязнили корень проекта");
                    }

                    using var doc = JsonDocument.Parse(File.ReadAllText(metaPath));
                    using var manifestDoc = JsonDocument.Parse(File.ReadAllText(manifestPath));
                    string metaRunId = doc.RootElement.GetProperty("RunId").GetString()!;
                    string manifestRunId = manifestDoc.RootElement.GetProperty("RunId").GetString()!;
                    if (!metaRunId.Equals(manifestRunId, StringComparison.Ordinal)
                        || manifestDoc.RootElement.GetProperty("Inputs").GetArrayLength() != files.Count)
                    {
                        throw new InvalidOperationException($"{scene}: manifest не соответствует meta/input.");
                    }
                    foreach (var input in manifestDoc.RootElement.GetProperty("Inputs").EnumerateArray())
                    {
                        string hash = input.GetProperty("Sha256").GetString() ?? string.Empty;
                        if (hash.Length != 64)
                            throw new InvalidOperationException($"{scene}: некорректный SHA-256 в manifest.");
                        double samplingPercent = input.GetProperty("SamplingPercent").GetDouble();
                        if (samplingPercent <= 0 || samplingPercent > 100)
                            throw new InvalidOperationException($"{scene}: некорректный процент выборки в manifest.");
                    }
                    if (File.ReadAllText(reportPath).Contains(
                        "Составлен в соответствии", StringComparison.OrdinalIgnoreCase))
                    {
                        throw new InvalidOperationException($"{scene}: отчёт содержит неподтверждённое нормативное заявление.");
                    }
                    var boundary = doc.RootElement.GetProperty("Boundary");
                    if (boundary.GetArrayLength() < 3
                        || !boundary[0].TryGetProperty("X", out _)
                        || !boundary[0].TryGetProperty("Y", out _))
                    {
                        throw new InvalidOperationException($"{scene}: AOI не сериализован координатами X/Y");
                    }
                    var epochs = doc.RootElement.GetProperty("Epochs");
                    if (epochs.GetArrayLength() != files.Count)
                        throw new InvalidOperationException($"{scene}: число эпох в meta.json не совпадает с LAS");

                    double previousCut = -1.0;
                    for (int i = 0; i < epochs.GetArrayLength(); i++)
                    {
                        var epoch = epochs[i];
                        double cut = epoch.GetProperty("CutVolume").GetDouble();
                        double? rmse = epoch.GetProperty("RmsStableZone").ValueKind == JsonValueKind.Number
                            ? epoch.GetProperty("RmsStableZone").GetDouble()
                            : null;
                        double coverage = epoch.GetProperty("CoveragePercent").GetDouble();
                        int removed = epoch.GetProperty("MachineryRemoved").GetInt32();
                        string registrationMode = epoch.GetProperty("RegistrationMode").GetString() ?? string.Empty;
                        if (i == 0 && registrationMode != "BASE")
                            throw new InvalidOperationException($"{scene}: базовая эпоха имеет неверный режим регистрации");
                        if (i > 0 && registrationMode != "ICP_STABLE_ZONE")
                            throw new InvalidOperationException($"{scene}, эпоха {i}: ICP не применён на контрольной сцене");
                        var views = epoch.GetProperty("Views");
                        if (views.GetArrayLength() != 2)
                            throw new InvalidOperationException($"{scene}, эпоха {i}: ожидались слоты RAW и CLEAN");
                        foreach (JsonElement view in views.EnumerateArray())
                        {
                            foreach (JsonElement node in view.GetProperty("Octree").GetProperty("Nodes").EnumerateArray())
                            {
                                if (node.GetProperty("Level").GetInt32() == 1
                                    && node.GetProperty("PointCount").GetInt32() > 60_000)
                                {
                                    throw new InvalidOperationException(
                                        $"{scene}, эпоха {i}: viewer-узел превышает лимит 60 000 точек");
                                }
                            }
                        }
                        string rawPath = Path.Combine(resultDir, views[0].GetProperty("BinFile").GetString()!);
                        string cleanPath = Path.Combine(resultDir, views[1].GetProperty("BinFile").GetString()!);

                        if (removed == 0)
                            throw new InvalidOperationException($"{scene}, эпоха {i}: техника не распознана");
                        if (CountBinaryClass(rawPath, Point3D.ClassMachinery) == 0)
                            throw new InvalidOperationException($"{scene}, эпоха {i}: в RAW нет техники");
                        if (CountBinaryClass(cleanPath, Point3D.ClassMachinery) != 0)
                            throw new InvalidOperationException($"{scene}, эпоха {i}: техника попала в viewer BIN");
                        if (scene == SceneType.Warehouse
                            && CountBinaryClass(cleanPath, Point3D.ClassBuilding) == 0)
                        {
                            throw new InvalidOperationException("Warehouse: ангары ошибочно удалены из CLEAN");
                        }
                        if (i == 0 && Math.Abs(cut) > 0.01)
                            throw new InvalidOperationException($"{scene}: у базиса CutVolume={cut}, должно быть 0");
                        if (i > 0 && cut + 0.5 < previousCut)
                            throw new InvalidOperationException($"{scene}: выемка не монотонна на эпохе {i}");
                        if (i > 0 && rmse.HasValue && rmse.Value > 0.08)
                            throw new InvalidOperationException($"{scene}, эпоха {i}: RMS {rmse:F3} м превышает 0.08 м");
                        if (i > 0 && coverage < 90.0)
                            throw new InvalidOperationException($"{scene}, эпоха {i}: покрытие DEM {coverage:F1}% ниже 90%");

                        previousCut = cut;
                    }

                    double lastCut = epochs[epochs.GetArrayLength() - 1].GetProperty("CutVolume").GetDouble();
                    if (lastCut < 10.0)
                        throw new InvalidOperationException($"{scene}: выемка последней эпохи {lastCut} м³ слишком мала");

                    Console.WriteLine(
                        $"SCENE OK: {scene} | техника удалена | "
                        + $"эвристика recall {machineryRecall:P0}, FP {machineryFalsePositiveRate:P2} | "
                        + $"эпох {files.Count} | итог {lastCut:F2} м³");
                }

                Console.WriteLine("\nSELFTEST OK: математика + LAS 1.2–1.4 formats 0–10 + LAZ roundtrip + одиночный RAW/CLEAN + Quarry + Warehouse + Crater");
                return 0;
            }
            catch (Exception ex)
            {
                Console.WriteLine("FAIL: " + ex);
                return 1;
            }
            finally
            {
                workspace.SetProjectDirectory(previousDir);
                workspace.ActiveResultsDirectory = previousActiveResults;
                workspace.VoxelStep = previousVoxel;
                workspace.SelectedScene = previousScene;
                try { Directory.Delete(rootDir, true); } catch { }
            }
        }

        public static int RunStressTest(ProjectWorkspace workspace, int pointCount)
        {
            const float spacing = 0.25f;
            const float excavationRadius = 40.0f;
            int side = (int)Math.Ceiling(Math.Sqrt(pointCount));
            var baseline = new List<Point3D>(pointCount);
            var current = new List<Point3D>(pointCount);
            var stopwatch = Stopwatch.StartNew();
            string stressDirectory = Path.Combine(
                Path.GetTempPath(),
                "dronelidar_stress_" + Guid.NewGuid().ToString("N")[..8]);
            Directory.CreateDirectory(stressDirectory);

            try
            {
                for (int i = 0; i < pointCount; i++)
                {
                    int xIndex = i % side;
                    int yIndex = i / side;
                    float x = (xIndex - side * 0.5f) * spacing;
                    float y = (yIndex - side * 0.5f) * spacing;
                    float terrain = 0.02f * MathF.Sin(x * 0.03f) * MathF.Cos(y * 0.03f);
                    bool excavated = x * x + y * y <= excavationRadius * excavationRadius;
                    baseline.Add(new Point3D(x, y, terrain, 150, 135, 105, Point3D.ClassGround));
                    current.Add(new Point3D(x, y, terrain - (excavated ? 1.0f : 0.0f), 150, 135, 105, Point3D.ClassGround));
                }

                string lasPath = Path.Combine(stressDirectory, "stress.las");
                SyntheticScenes.WriteLas14File(lasPath, baseline);
                List<Point3D> sampledLas = PointCloudLoader.LoadLas(
                    lasPath,
                    stressDirectory,
                    new ProjectConfig(),
                    persistProjectChanges: false,
                    maxPoints: Math.Min(1_000_000, pointCount)).Points;
                if (sampledLas.Count == 0 || sampledLas.Count > Math.Min(1_000_000, pointCount))
                    throw new InvalidOperationException("Потоковое чтение LAS нарушило лимит выборки.");
                sampledLas = null!;

                baseline = MathApparatus.ClassifyGroundAndObjects(baseline);
                current = MathApparatus.ClassifyGroundAndObjects(current);
                var baselineSets = VoxelProcessor.BuildCloudViews(baseline, 0.08f);
                var currentSets = VoxelProcessor.BuildCloudViews(current, 0.08f);
                var aoi = BoundaryPolygon.CreateCircle(excavationRadius + 1.0f, 64);
                VolumeBalance result = MathApparatus.CalculateVolumeBalance(
                    baselineSets.Analysis,
                    currentSets.Analysis,
                    spacing,
                    aoi,
                    1.65f,
                    1.20f,
                    filterMachinery: false);
                stopwatch.Stop();

                double expected = Math.PI * excavationRadius * excavationRadius;
                double relativeError = Math.Abs(result.CutVolume - expected) / expected;
                long workingSet = Process.GetCurrentProcess().PeakWorkingSet64;
                Console.WriteLine(
                    $"STRESS: {pointCount:N0} точек/эпоха | {stopwatch.Elapsed.TotalSeconds:F2} с | "
                    + $"peak working set {workingSet / (1024.0 * 1024.0):F0} МБ | "
                    + $"объём {result.CutVolume:F2} м³ | ошибка {relativeError:P2}");

                if (relativeError > 0.02 || result.CoveragePercent < 99.0)
                {
                    Console.WriteLine("STRESS FAIL: объём или покрытие вышли за допустимую границу.");
                    return 1;
                }
                Console.WriteLine("STRESS OK");
                return 0;
            }
            catch (Exception ex)
            {
                Console.WriteLine("STRESS FAIL: " + ex.Message);
                return 1;
            }
            finally
            {
                try { Directory.Delete(stressDirectory, true); } catch { }
            }
        }

        private static void RunMathematicalRegressionTests(string rootDir)
        {
            string testDir = Path.Combine(rootDir, "math");
            Directory.CreateDirectory(testDir);

            var baseCloud = new List<Point3D>();
            var currentCloud = new List<Point3D>();
            for (int x = 0; x < 12; x++)
            {
                for (int y = 0; y < 12; y++)
                {
                    baseCloud.Add(new Point3D(x, y, 10, 120, 120, 120, Point3D.ClassGround));
                    float z = x >= 3 && x < 7 && y >= 3 && y < 7 ? 9 : 10;
                    currentCloud.Add(new Point3D(x, y, z, 120, 120, 120, Point3D.ClassGround));
                }
            }

            string csvPath = Path.Combine(testDir, "analytic.csv");
            VolumeBalance analytic = MathApparatus.CalculateVolumeBalance(
                baseCloud, currentCloud, 1.0f, null, 1.0f, 1.0f, true, csvPath);
            if (Math.Abs(analytic.CutVolume - 16.0) > 0.001 || Math.Abs(analytic.FillVolume) > 0.001)
                throw new InvalidOperationException(
                    $"Аналитический объём неверен: cut={analytic.CutVolume:F3}, fill={analytic.FillVolume:F3}");

            double csvVolume = 0;
            foreach (string line in File.ReadLines(csvPath).Skip(1))
            {
                string[] columns = line.Split(',');
                if (columns.Length >= 6)
                    csvVolume += double.Parse(columns[5], CultureInfo.InvariantCulture);
            }
            if (Math.Abs(csvVolume - analytic.CutVolume) > 0.001)
                throw new InvalidOperationException("Сумма CSV не совпадает с рассчитанным объёмом.");

            var boundary = new BoundaryPolygon();
            boundary.Vertices.Add(new Vector2(-2, -1));
            boundary.Vertices.Add(new Vector2(3, -1));
            boundary.Vertices.Add(new Vector2(3, 4));
            boundary.Vertices.Add(new Vector2(-2, 4));
            boundary.Save(testDir);
            BoundaryPolygon? loadedBoundary = BoundaryPolygon.TryLoad(testDir);
            if (loadedBoundary == null
                || loadedBoundary.Vertices.Count != 4
                || Vector2.Distance(loadedBoundary.Vertices[2], new Vector2(3, 4)) > 0.0001f)
            {
                throw new InvalidOperationException("AOI не проходит JSON round-trip.");
            }

            var longAoi = new BoundaryPolygon
            {
                Vertices = new List<Vector2>
                {
                    new Vector2(0, 0),
                    new Vector2(1_000_000, 0),
                    new Vector2(1_000_000, 1),
                    new Vector2(0, 1)
                }
            };
            var sparseGround = new List<Point3D>
            {
                new Point3D(0.5f, 0.5f, 1, 100, 100, 100, Point3D.ClassGround)
            };
            VolumeBalance adaptedDem = MathApparatus.CalculateVolumeBalance(
                sparseGround, sparseGround, 0.1f, longAoi, 1.0f, 1.0f);
            if (!float.IsFinite(adaptedDem.DemCellSize) || adaptedDem.DemCellSize < 9.9f)
                throw new InvalidOperationException("DEM не адаптировал шаг к большой расчётной зоне.");

            var voxelInput = new List<Point3D>();
            var random = new Random(1234);
            for (int i = 0; i < 4000; i++)
            {
                voxelInput.Add(new Point3D(
                    (float)random.NextDouble() * 5,
                    (float)random.NextDouble() * 5,
                    (float)random.NextDouble() * 2,
                    (byte)random.Next(40, 220),
                    (byte)random.Next(40, 220),
                    (byte)random.Next(40, 220),
                    Point3D.ClassGround));
            }
            var forward = VoxelProcessor.VoxelFilter(voxelInput, 0.25f);
            voxelInput.Reverse();
            var reverse = VoxelProcessor.VoxelFilter(voxelInput, 0.25f);
            if (forward.Count != reverse.Count
                || Vector3.Distance(SumCoordinates(forward), SumCoordinates(reverse)) > 0.001f)
            {
                throw new InvalidOperationException("Voxel filter зависит от порядка входных точек.");
            }

            var mixedVoxel = new List<Point3D>
            {
                new Point3D(1.001f, 2.001f, 0.001f, 120, 110, 90, Point3D.ClassGround),
                new Point3D(1.002f, 2.002f, 0.002f, 240, 170, 10, Point3D.ClassMachinery)
            };
            var separated = VoxelProcessor.BuildCloudViews(mixedVoxel, 0.08f);
            if (separated.Raw.Count != 1
                || separated.Raw[0].Classification != Point3D.ClassMachinery
                || separated.Clean.Count != 1
                || separated.Clean[0].Classification != Point3D.ClassGround
                || separated.Analysis.Count != 1
                || separated.Analysis[0].Classification != Point3D.ClassGround)
            {
                throw new InvalidOperationException("Разделение RAW/CLEAN/DEM удаляет землю вместе с техникой.");
            }

            var target = new List<Vector3>();
            random = new Random(77);
            for (int i = 0; i < 1500; i++)
            {
                target.Add(new Vector3(
                    (float)random.NextDouble() * 20 - 10,
                    (float)random.NextDouble() * 13 - 6,
                    (float)random.NextDouble() * 4
                        + MathF.Sin((float)random.NextDouble() * 3)));
            }
            Matrix4x4 applied = Matrix4x4.CreateFromYawPitchRoll(
                0.006f, -0.004f, 0.003f);
            applied.Translation = new Vector3(0.08f, -0.05f, 0.03f);
            var source = target.Select(point => Vector3.Transform(point, applied)).ToList();
            var (transform, _, reliable) = MathApparatus.AlignCloudsICP(
                source, target, 12, maxAllowedShift: 0.35f);
            if (!reliable)
                throw new InvalidOperationException("ICP отклонил корректное малое 6-DoF преобразование.");

            double alignmentError = 0;
            for (int i = 0; i < source.Count; i++)
                alignmentError += Vector3.Distance(Vector3.Transform(source[i], transform), target[i]);
            alignmentError /= source.Count;
            if (alignmentError > 0.03)
                throw new InvalidOperationException($"ICP дал среднюю ошибку {alignmentError:F4} м.");

            var tooSmall = target.Take(20).ToList();
            if (MathApparatus.AlignCloudsICP(tooSmall, tooSmall).IsReliable)
                throw new InvalidOperationException("ICP принял набор с недостаточным числом соответствий.");

            var names = new List<string> { "epoch_10.las", "epoch_2.las", "epoch_1.las" };
            names.Sort(ProjectWorkspace.CompareFileNamesNaturally);
            if (!names.SequenceEqual(new[] { "epoch_1.las", "epoch_2.las", "epoch_10.las" }))
                throw new InvalidOperationException("Естественная сортировка эпох работает неверно.");
        }

        private static Vector3 SumCoordinates(List<Point3D> points)
        {
            Vector3 sum = Vector3.Zero;
            foreach (var point in points) sum += new Vector3(point.X, point.Y, point.Z);
            return sum;
        }

        private static void RunLasReaderFixtures(string rootDir)
        {
            var formats = new (byte Minor, byte Format, ushort RecordLength, int RgbOffset)[]
            {
                (2, 0, 20, -1), (2, 1, 28, -1), (2, 2, 26, 20), (2, 3, 34, 28),
                (3, 4, 57, -1), (3, 5, 63, 28),
                (4, 6, 30, -1), (4, 7, 36, 30), (4, 8, 38, 30),
                (4, 9, 59, -1), (4, 10, 67, 30)
            };
            foreach (var fixture in formats)
            {
                string dir = Path.Combine(rootDir, $"las_1_{fixture.Minor}_fmt_{fixture.Format}");
                Directory.CreateDirectory(dir);
                string path = Path.Combine(dir, "fixture.las");
                WriteMinimalLasFixture(
                    path,
                    fixture.Minor,
                    fixture.Format,
                    fixture.RecordLength,
                    fixture.RgbOffset);
                List<Point3D> loaded = PointCloudLoader.LoadLas(
                    path,
                    dir,
                    new ProjectConfig(),
                    persistProjectChanges: false,
                    maxPoints: 100).Points;
                byte expectedR = fixture.RgbOffset >= 0 ? (byte)0xAB : (byte)(1000 >> 8);
                byte expectedG = fixture.RgbOffset >= 0 ? (byte)0x6C : expectedR;
                byte expectedB = fixture.RgbOffset >= 0 ? (byte)0x2D : expectedR;
                if (loaded.Count != 1
                    || loaded[0].Classification != Point3D.ClassGround
                    || loaded[0].R != expectedR
                    || loaded[0].G != expectedG
                    || loaded[0].B != expectedB)
                {
                    throw new InvalidOperationException(
                        $"LAS 1.{fixture.Minor} format {fixture.Format}: fixture прочитан неверно.");
                }
            }
        }

        private static void RunLazReaderFixture(string rootDir)
        {
            string dir = Path.Combine(rootDir, "laz_roundtrip");
            Directory.CreateDirectory(dir);
            string lasPath = Path.Combine(dir, "epoch_2.las");
            string lazPath = Path.Combine(dir, "epoch_1.laz");
            WriteMinimalLasFixture(lasPath, 4, 7, 36, 30);

            using (var source = new LasReader(lasPath))
            using (var destination = new LazWriter(lazPath))
            {
                var header = new HeaderBlockBuilder(source.Header);
                header.SetCompressed();
                destination.Write(header.HeaderBlock, source.VariableLengthRecords);
                for (ulong i = 0; i < source.Header.NumberOfPointRecords; i++)
                {
                    LasPointSpan point = source.ReadPointDataRecord();
                    if (point.PointDataRecord == null)
                        throw new InvalidDataException("LAS fixture неожиданно оборван при создании LAZ.");
                    destination.Write(point.PointDataRecord, point.ExtraBytes);
                }
                foreach (ExtendedVariableLengthRecord record in source.ExtendedVariableLengthRecords)
                    destination.Write(record);
            }

            ScanLoadResult lazResult = PointCloudLoader.LoadLaz(
                lazPath,
                dir,
                new ProjectConfig(),
                persistProjectChanges: false,
                maxPoints: 100);
            List<Point3D> loaded = lazResult.Points;
            if (loaded.Count != 1
                || loaded[0].Classification != Point3D.ClassGround
                || loaded[0].R != 0xAB
                || loaded[0].G != 0x6C
                || loaded[0].B != 0x2D
                || lazResult.Metadata.SourceFormat != "LAZ"
                || !lazResult.Metadata.IsCompressed)
            {
                throw new InvalidOperationException("LAZ roundtrip: координаты, классы или RGB прочитаны неверно.");
            }

            var scanned = ProjectWorkspace.ScanInputFiles(dir).files;
            if (scanned.Count != 2
                || Path.GetFileName(scanned[0]) != "epoch_1.laz"
                || Path.GetFileName(scanned[1]) != "epoch_2.las")
            {
                throw new InvalidOperationException("Совместное сканирование и сортировка LAS/LAZ работают неверно.");
            }
        }

        private static void WriteMinimalLasFixture(
            string path,
            byte versionMinor,
            byte pointFormat,
            ushort recordLength,
            int rgbOffset)
        {
            bool modern = pointFormat >= 6;
            ushort headerSize = modern ? (ushort)375 : versionMinor >= 3 ? (ushort)235 : (ushort)227;
            const uint pointCount = 2;
            const double scale = 0.01;
            const double offsetX = 100;
            const double offsetY = 200;
            const double offsetZ = 10;

            using var stream = File.Create(path);
            using var writer = new BinaryWriter(stream);
            writer.Write(Encoding.ASCII.GetBytes("LASF"));
            writer.Write((ushort)0);
            writer.Write((ushort)0);
            writer.Write(new byte[16]);
            writer.Write((byte)1);
            writer.Write(versionMinor);
            writer.Write(SyntheticScenes.PadAscii("SELFTEST", 32));
            writer.Write(SyntheticScenes.PadAscii("DroneLiDAR", 32));
            writer.Write((ushort)1);
            writer.Write((ushort)2026);
            writer.Write(headerSize);
            writer.Write((uint)headerSize);
            writer.Write((uint)0);
            writer.Write(pointFormat);
            writer.Write(recordLength);
            writer.Write(modern ? 0u : pointCount);
            for (int i = 0; i < 5; i++) writer.Write(i == 0 && !modern ? pointCount : 0u);
            writer.Write(scale); writer.Write(scale); writer.Write(scale);
            writer.Write(offsetX); writer.Write(offsetY); writer.Write(offsetZ);
            writer.Write(111.0); writer.Write(110.0);
            writer.Write(221.0); writer.Write(220.0);
            writer.Write(16.0); writer.Write(15.0);

            if (modern)
            {
                writer.Write((ulong)0);
                writer.Write((ulong)0);
                writer.Write((uint)0);
                writer.Write((ulong)pointCount);
                for (int i = 0; i < 15; i++) writer.Write(i == 0 ? (ulong)pointCount : 0UL);
            }
            else if (versionMinor >= 3)
            {
                writer.Write((ulong)0);
            }

            WriteFixturePoint(writer, pointFormat, recordLength, rgbOffset, 1000, 2000, 500, withheld: false);
            WriteFixturePoint(writer, pointFormat, recordLength, rgbOffset, 1100, 2100, 600, withheld: true);
        }

        private static void WriteFixturePoint(
            BinaryWriter writer,
            byte pointFormat,
            ushort recordLength,
            int rgbOffset,
            int x,
            int y,
            int z,
            bool withheld)
        {
            bool modern = pointFormat >= 6;
            byte[] record = new byte[recordLength];
            BinaryPrimitives.WriteInt32LittleEndian(record.AsSpan(0, 4), x);
            BinaryPrimitives.WriteInt32LittleEndian(record.AsSpan(4, 4), y);
            BinaryPrimitives.WriteInt32LittleEndian(record.AsSpan(8, 4), z);
            BinaryPrimitives.WriteUInt16LittleEndian(record.AsSpan(12, 2), 1000);
            record[14] = modern ? (byte)0x11 : (byte)0x09;
            if (modern)
            {
                record[15] = withheld ? (byte)0x04 : (byte)0;
                record[16] = Point3D.ClassGround;
            }
            else
            {
                record[15] = withheld
                    ? (byte)(Point3D.ClassGround | 0x80)
                    : Point3D.ClassGround;
            }
            if (rgbOffset >= 0)
            {
                BinaryPrimitives.WriteUInt16LittleEndian(record.AsSpan(rgbOffset, 2), 0xAB00);
                BinaryPrimitives.WriteUInt16LittleEndian(record.AsSpan(rgbOffset + 2, 2), 0x6C00);
                BinaryPrimitives.WriteUInt16LittleEndian(record.AsSpan(rgbOffset + 4, 2), 0x2D00);
            }
            writer.Write(record);
        }

        private static int CountBinaryClass(string path, byte classification)
        {
            if (!File.Exists(path)) return -1;
            byte[] bytes = File.ReadAllBytes(path);
            int count = 0;
            for (int offset = 15; offset < bytes.Length; offset += 16)
            {
                if (bytes[offset] == classification) count++;
            }
            return count;
        }
    }
}
