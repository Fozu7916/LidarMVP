using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;

namespace DroneLiDAR
{
    public static class PipelineRunner
    {
        public static void Run(
            ProjectWorkspace workspace,
            List<string> inputFiles,
            bool singleScanPreview = false,
            bool quietMode = false)
        {
            Console.WriteLine(singleScanPreview
                ? "\n=== ОДИНОЧНЫЙ ПРОСМОТР: LAS/LAZ → классификация → RAW/CLEAN ==="
                : "\n=== КОНВЕЙЕР: чтение LAS/LAZ → классификация → объёмы ===");

            if ((!singleScanPreview && inputFiles.Count < 2)
                || (singleScanPreview && inputFiles.Count != 1))
            {
                throw new InvalidDataException(
                    singleScanPreview
                        ? $"Для одиночного просмотра нужен ровно один файл, найдено: {inputFiles.Count}."
                        : $"Для расчёта нужны минимум две эпохи (базис и повторная съёмка), найдено: {inputFiles.Count}.");
            }

            var proj = ProjectConfig.LoadOrCreate(workspace.WorkDirectory);
            if (singleScanPreview)
            {
                proj = new ProjectConfig
                {
                    MaterialDensity = proj.MaterialDensity,
                    BulkingFactor = proj.BulkingFactor,
                    SensorInfo = proj.SensorInfo,
                    CoordinateSystemInfo = proj.CoordinateSystemInfo
                };
            }
            LidarPipeline.CurrentProject = proj;
            Stopwatch globalSw = Stopwatch.StartNew();
            string runId = DateTime.UtcNow.ToString("yyyyMMddTHHmmssZ", CultureInfo.InvariantCulture)
                + "-" + Guid.NewGuid().ToString("N")[..8];
            string resultsRoot = workspace.GetResultsRoot();
            string runDirectory = Path.Combine(resultsRoot, ".inprogress-" + runId);
            string finalRunDirectory = Path.Combine(resultsRoot, runId);
            Directory.CreateDirectory(runDirectory);
            int maxLoadPoints = ComputeSafePointLimit();
            EnsureSufficientDiskSpace(runDirectory, inputFiles.Count, maxLoadPoints);
            Console.WriteLine($"  [Ресурсы] лимит загрузки одной эпохи: {maxLoadPoints:N0} точек");

            var inputSnapshots = inputFiles.ToDictionary(
                path => Path.GetFullPath(path),
                path =>
                {
                    var info = new FileInfo(path);
                    return (info.Length, info.LastWriteTimeUtc);
                },
                StringComparer.OrdinalIgnoreCase);

            BoundaryPolygon? aoi = singleScanPreview
                ? null
                : BoundaryPolygon.TryLoad(workspace.WorkDirectory, proj);
            var metaEpochs = new List<object>();
            var reportEpochs = new List<EpochReportData>();
            var lasMetadata = new List<LasFileMetadata>();
            var runWarnings = new List<string>();
            if (singleScanPreview)
            {
                runWarnings.Add(
                    "Одиночный просмотр: объёмы, покрытие, RMS и совместимость эпох не рассчитывались.");
            }

            float cellSize = Math.Max(0.10f, workspace.VoxelStep * 1.5f);
            List<Vector3>? stableBaseVectors = null;
            List<Point3D>? baseCloud = null;

            for (int i = 0; i < inputFiles.Count; i++)
            {
                string currentFile = inputFiles[i];
                bool isBase = i == 0;
                string stageType = singleScanPreview ? "PREVIEW" : isBase ? "BASE" : "PROGRESS";
                string stageTitle = singleScanPreview
                    ? "Одиночный скан"
                    : isBase
                    ? "Скан 1: Базисный горизонт"
                    : $"Скан {i + 1}: Мониторинг #{i}";

                Console.WriteLine($"\n--- {stageTitle.ToUpper()} ({Path.GetFileName(currentFile)}) ---");

                List<Point3D> rawPoints;
                try
                {
                    Stopwatch readSw = Stopwatch.StartNew();
                    rawPoints = LidarPipeline.LoadScanAuto(
                        currentFile,
                        singleScanPreview ? runDirectory : workspace.WorkDirectory,
                        maxLoadPoints);
                    if (singleScanPreview)
                        proj = LidarPipeline.CurrentProject;
                    lasMetadata.Add(LidarPipeline.LastMetadata);
                    readSw.Stop();
                    string inputFormat = Path.GetExtension(currentFile).TrimStart('.').ToUpperInvariant();
                    Console.WriteLine($"  [Чтение {inputFormat}]: {readSw.ElapsedMilliseconds} мс | Точек: {rawPoints.Count:N0}");
                }
                catch (Exception ex)
                {
                    Console.WriteLine($"  [ОШИБКА чтения] {ex.Message}");
                    continue;
                }

                if (rawPoints.Count == 0)
                {
                    Console.WriteLine("  [ПРОПУСК] Пустое облако.");
                    continue;
                }
                int sourcePointCount = rawPoints.Count;

                if (aoi == null)
                {
                    aoi = BoundaryPolygon.CreateInsetFromCloud(rawPoints);
                    aoi.Save(singleScanPreview ? runDirectory : workspace.WorkDirectory);
                    Console.WriteLine($"  [AOI] Контур рассчитан по первому скану ({aoi.Vertices.Count} вершин).");
                }
                else if (i == 0)
                {
                    Console.WriteLine($"  [AOI] Загружен контур расчётной зоны ({aoi.Vertices.Count} вершин).");
                }

                Stopwatch filterSw = Stopwatch.StartNew();
                var classifiedPoints = MathApparatus.ClassifyGroundAndObjects(rawPoints, gridCellSize: 0.5f, heightThreshold: 0.25f);
                rawPoints = null!;
                filterSw.Stop();
                Console.WriteLine($"  [Классификация рельефа / техники]: {filterSw.ElapsedMilliseconds} мс");

                List<Point3D> masterCloud;
                string registrationMode = isBase ? "BASE" : "DIRECT_RTK";
                float? icpErrorMetres = null;
                if (stableBaseVectors != null)
                {
                    Stopwatch icpSw = Stopwatch.StartNew();
                    var stableCurrentVectors = ExtractStableVectors(classifiedPoints, aoi);
                    var (icpTransform, error, isReliable) = MathApparatus.AlignCloudsICP(
                        stableCurrentVectors, stableBaseVectors, 8, maxAllowedShift: 0.35f);

                    if (isReliable)
                    {
                        registrationMode = "ICP_STABLE_ZONE";
                        icpErrorMetres = error;
                        masterCloud = new List<Point3D>(classifiedPoints.Count);
                        for (int j = 0; j < classifiedPoints.Count; j++)
                        {
                            var p = classifiedPoints[j];
                            var v = Vector3.Transform(new Vector3(p.X, p.Y, p.Z), icpTransform);
                            masterCloud.Add(new Point3D(v.X, v.Y, v.Z, p.R, p.G, p.B, p.Classification, p.ReturnInfo));
                        }
                        Console.WriteLine($"  [Опорный ICP]: сшито ({icpSw.ElapsedMilliseconds} мс), невязка: {error:F4} м");
                    }
                    else
                    {
                        string detail = float.IsFinite(error) ? $"невязка {error:F3} м" : "недостаточно надёжных соответствий";
                        Console.WriteLine($"  [RTK-контроль]: ICP отклонён ({detail}). Сохранена прямая RTK-привязка.");
                        runWarnings.Add(
                            $"Эпоха {i}: ICP по стабильной зоне отклонён ({detail}); использована прямая RTK-привязка.");
                        masterCloud = classifiedPoints;
                    }
                    icpSw.Stop();
                }
                else
                {
                    masterCloud = classifiedPoints;
                }

                List<Point3D> optimizedCloud;
                List<Point3D> exportCloud;
                List<Point3D> analysisCloud;
                int machinery;
                int veg;
                if (singleScanPreview)
                {
                    optimizedCloud = masterCloud;
                    exportCloud = new List<Point3D>(masterCloud.Count);
                    machinery = 0;
                    veg = 0;
                    for (int j = 0; j < masterCloud.Count; j++)
                    {
                        Point3D point = masterCloud[j];
                        if (point.Classification == Point3D.ClassMachinery)
                            machinery++;
                        if (point.Classification == Point3D.ClassLowVeg
                            || point.Classification == Point3D.ClassMediumVeg
                            || point.Classification == Point3D.ClassHighVeg)
                        {
                            veg++;
                        }
                        if (!Point3D.IsRemovedFromCleanView(point.Classification))
                            exportCloud.Add(point);
                    }
                    analysisCloud = new List<Point3D>();
                }
                else
                {
                    var voxelized = LidarPipeline.VoxelizeForPipeline(masterCloud, workspace.VoxelStep);
                    optimizedCloud = voxelized.Raw;
                    exportCloud = voxelized.Clean;
                    analysisCloud = voxelized.Analysis;
                    machinery = voxelized.MachineryRemoved;
                    veg = voxelized.VegetationRemoved;
                }
                Console.WriteLine($"  [Фильтр]: удалено техники {machinery:N0} | растительности {veg:N0} | экспорт {exportCloud.Count:N0}");

                var balance = new VolumeBalance(
                    0, 0, 0, 0, 0,
                    proj.MaterialDensity,
                    proj.BulkingFactor,
                    double.NaN);

                if (isBase)
                {
                    if (!singleScanPreview)
                    {
                        baseCloud = analysisCloud;
                        stableBaseVectors = ExtractStableVectors(analysisCloud, aoi);
                        if (stableBaseVectors.Count < 300)
                        {
                            runWarnings.Add(
                                "Вне AOI найдено менее 300 стабильных точек ground; защитная ICP-регистрация недоступна.");
                        }
                        Console.WriteLine("  [Базис] Зафиксирован. Последующие сканы сравниваются с ним.");
                    }
                    else
                    {
                        Console.WriteLine("  [Просмотр] Подготовлены независимые версии RAW и CLEAN.");
                    }
                }
                else if (baseCloud != null)
                {
                    string gridCsvPath = Path.Combine(runDirectory, $"grid_diff_epoch_{i}.csv");
                    balance = MathApparatus.CalculateVolumeBalance(
                        baseCloud, analysisCloud, cellSize, aoi,
                        proj.MaterialDensity, proj.BulkingFactor, filterMachinery: false, exportGridCsv: gridCsvPath);
                }

                string rmsText = double.IsFinite(balance.RmseElevation)
                    ? $"{balance.RmseElevation:F3} м"
                    : "не оценено";
                if (!singleScanPreview)
                    Console.WriteLine($"  [Объёмы]: выемка +{balance.CutVolume:N2} м³ ({balance.MaterialWeightTon:N1} т) | насыпь {balance.FillVolume:N2} м³ | RMS стабильной зоны {rmsText}");
                if (!isBase && balance.CoveragePercent < 50.0)
                {
                    throw new InvalidDataException(
                        $"Эпоха {i}: покрытие DEM {balance.CoveragePercent:F1}% ниже аварийного порога 50%. "
                        + "Проверьте перекрытие, AOI и систему координат.");
                }
                if (!isBase && double.IsFinite(balance.RmseElevation) && balance.RmseElevation > 0.25)
                {
                    throw new InvalidDataException(
                        $"Эпоха {i}: RMS стабильной зоны {balance.RmseElevation:F3} м превышает аварийный порог 0,25 м.");
                }
                if (!isBase && double.IsFinite(balance.RmseElevation) && balance.RmseElevation > 0.08)
                {
                    string warning = $"Эпоха {i}: RMS стабильной зоны выше 0,08 м.";
                    runWarnings.Add(warning);
                    Console.WriteLine($"  [ВНИМАНИЕ] {warning}");
                }
                if (!isBase && !double.IsFinite(balance.RmseElevation))
                    runWarnings.Add($"Эпоха {i}: RMS стабильной зоны не оценён — недостаточно валидных ячеек вне AOI.");
                if (!isBase && balance.CoveragePercent < 90.0)
                    runWarnings.Add($"Эпоха {i}: покрытие валидными DEM-ячейками {balance.CoveragePercent:F1}%.");

                string rawBinFile = $"epoch_{i}_raw.bin";
                string cleanBinFile = $"epoch_{i}_clean.bin";
                LidarPipeline.ExportToBinary(optimizedCloud, Path.Combine(runDirectory, rawBinFile));
                LidarPipeline.ExportToBinary(exportCloud, Path.Combine(runDirectory, cleanBinFile));
                var rawOctree = LidarPipeline.BuildAndExportOctreeLOD(
                    optimizedCloud, runDirectory, $"epoch_{i}_raw", maxPointsPerNode: 60000);
                var cleanOctree = LidarPipeline.BuildAndExportOctreeLOD(
                    exportCloud, runDirectory, $"epoch_{i}_clean", maxPointsPerNode: 60000);

                metaEpochs.Add(new
                {
                    Id = i,
                    StageType = stageType,
                    Title = stageTitle,
                    Views = new object[]
                    {
                        new
                        {
                            Kind = "RAW",
                            Title = $"{stageTitle}: До фильтрации",
                            BinFile = rawBinFile,
                            Octree = rawOctree,
                            PointCount = optimizedCloud.Count
                        },
                        new
                        {
                            Kind = "CLEAN",
                            Title = $"{stageTitle}: После фильтрации",
                            BinFile = cleanBinFile,
                            Octree = cleanOctree,
                            PointCount = exportCloud.Count
                        }
                    },
                    CutVolume = Math.Round(balance.CutVolume, 2),
                    BulkedVolume = Math.Round(balance.BulkedVolume, 2),
                    WeightTon = Math.Round(balance.MaterialWeightTon, 1),
                    FillVolume = Math.Round(balance.FillVolume, 2),
                    NetVolume = Math.Round(balance.NetVolume, 2),
                    AreaCut = Math.Round(balance.AreaCut, 1),
                    RmsStableZone = double.IsFinite(balance.RmseElevation)
                        ? Math.Round(balance.RmseElevation, 3)
                        : (double?)null,
                    StableCellCount = balance.StableCellCount,
                    CoveragePercent = Math.Round(balance.CoveragePercent, 1),
                    DemCellSizeMetres = float.IsFinite(balance.DemCellSize)
                        ? Math.Round(balance.DemCellSize, 4)
                        : (double?)null,
                    MaxDepth = Math.Round(balance.MaxDepth, 2),
                    SourcePointCount = sourcePointCount,
                    ExportPointCount = exportCloud.Count,
                    RegistrationMode = registrationMode,
                    IcpErrorMetres = icpErrorMetres.HasValue
                        ? Math.Round(icpErrorMetres.Value, 4)
                        : (double?)null,
                    MachineryRemoved = machinery,
                    VegetationRemoved = veg
                });

                reportEpochs.Add(new EpochReportData
                {
                    Id = i,
                    Title = stageTitle,
                    FileName = Path.GetFileName(currentFile),
                    CutVolume = Math.Round(balance.CutVolume, 2),
                    BulkedVolume = Math.Round(balance.BulkedVolume, 2),
                    MaterialWeightTon = Math.Round(balance.MaterialWeightTon, 1),
                    FillVolume = Math.Round(balance.FillVolume, 2),
                    NetVolume = Math.Round(balance.NetVolume, 2),
                    AreaCut = Math.Round(balance.AreaCut, 1),
                    AreaFill = Math.Round(balance.AreaFill, 1),
                    MaxDepth = Math.Round(balance.MaxDepth, 2),
                    RmseElevation = double.IsFinite(balance.RmseElevation)
                        ? Math.Round(balance.RmseElevation, 3)
                        : null,
                    StableCellCount = balance.StableCellCount,
                    CoveragePercent = Math.Round(balance.CoveragePercent, 1),
                    SourcePointCount = sourcePointCount,
                    ExportPointCount = exportCloud.Count,
                    MachineryRemoved = machinery,
                    VegetationRemoved = veg
                });
            }

            if (aoi == null) aoi = BoundaryPolygon.CreateCircle(12.0f);
            int minimumProcessedFiles = singleScanPreview ? 1 : 2;
            if (reportEpochs.Count != inputFiles.Count || reportEpochs.Count < minimumProcessedFiles)
            {
                throw new InvalidDataException(
                    $"Результат не опубликован: обработано файлов {reportEpochs.Count} из {inputFiles.Count}; "
                    + $"требуется минимум {minimumProcessedFiles}.");
            }

            var metaData = new
            {
                SchemaVersion = 2,
                RunId = runId,
                RunMode = singleScanPreview ? "SINGLE_SCAN_PREVIEW" : "EPOCH_COMPARISON",
                Scene = workspace.SelectedScene.ToString(),
                Sensor = proj.SensorInfo,
                Boundary = aoi.Vertices,
                BoundaryIsAutoGenerated = aoi.IsAutoGenerated,
                BaseFile = inputFiles.Count > 0 ? Path.GetFileName(inputFiles[0]) : string.Empty,
                Epochs = metaEpochs
            };

            var jsonOptions = new JsonSerializerOptions { WriteIndented = true, IncludeFields = true };
            File.WriteAllText(Path.Combine(runDirectory, "meta.json"), JsonSerializer.Serialize(metaData, jsonOptions));
            if (aoi.IsAutoGenerated)
                runWarnings.Add("AOI создан автоматически и должен быть проверен оператором.");
            int filesWithoutWkt = lasMetadata.Count(m => string.IsNullOrWhiteSpace(m.CoordinateSystemWkt));
            if (filesWithoutWkt > 0)
            {
                runWarnings.Add(
                    $"CRS/WKT отсутствует в {filesWithoutWkt} из {lasMetadata.Count} входных LAS/LAZ; совместимость систем координат не доказана.");
            }
            int filesWithoutRgb = lasMetadata.Count(m => !m.HasRgb);
            if (filesWithoutRgb > 0)
            {
                runWarnings.Add(
                    $"RGB отсутствует в {filesWithoutRgb} из {lasMetadata.Count} входных LAS/LAZ; "
                    + "распознавание немаркированной техники не подтверждено. Требуется входной класс 64 или ручная проверка RAW/CLEAN.");
            }

            ReportGenerator.GenerateHtmlReport(
                Path.Combine(runDirectory, "report.html"),
                ProjectWorkspace.SceneLabel(workspace.SelectedScene),
                proj,
                reportEpochs,
                runId,
                aoi.IsAutoGenerated,
                runWarnings,
                singleScanPreview);
            if (singleScanPreview)
            {
                ProjectWorkspace.TryDelete(Path.Combine(runDirectory, "project.json"));
                ProjectWorkspace.TryDelete(Path.Combine(runDirectory, "boundary.json"));
            }
            Console.WriteLine("  [Контроль] Вычисление SHA-256 входных и выходных файлов...");
            WriteRunManifest(
                workspace,
                runDirectory,
                runId,
                inputFiles,
                inputSnapshots,
                proj,
                aoi,
                lasMetadata,
                runWarnings,
                maxLoadPoints,
                singleScanPreview);
            Directory.Move(runDirectory, finalRunDirectory);
            workspace.ActiveResultsDirectory = finalRunDirectory;
            File.WriteAllText(
                Path.Combine(resultsRoot, "latest.json"),
                JsonSerializer.Serialize(new
                {
                    RunId = runId,
                    RelativePath = runId,
                    CompletedUtc = DateTime.UtcNow
                }, jsonOptions),
                Encoding.UTF8);

            globalSw.Stop();
            Console.WriteLine($"\n[ИТОГ] {(singleScanPreview ? "Предпросмотр" : "Расчёт")} завершён за {globalSw.ElapsedMilliseconds} мс.");
            Console.WriteLine($"       Папка результата: {finalRunDirectory}");
            Console.WriteLine($"       Отчёт: {Path.Combine(finalRunDirectory, "report.html")}");
            Console.WriteLine(singleScanPreview
                ? "       Визуализация: пункт 6, слоты «До фильтрации» и «После фильтрации»."
                : "       Визуализация: пункт 6. Сканы обрабатываются в порядке естественной сортировки имён, первый = базис.");
        }

        private static void WriteRunManifest(
            ProjectWorkspace workspace,
            string runDirectory,
            string runId,
            List<string> inputFiles,
            Dictionary<string, (long Length, DateTime LastWriteUtc)> inputSnapshots,
            ProjectConfig project,
            BoundaryPolygon aoi,
            List<LasFileMetadata> lasMetadata,
            List<string> warnings,
            int maxLoadPoints,
            bool singleScanPreview)
        {
            var inputs = new List<object>();
            for (int i = 0; i < inputFiles.Count; i++)
            {
                string path = inputFiles[i];
                var info = new FileInfo(path);
                var initial = inputSnapshots[Path.GetFullPath(path)];
                if (info.Length != initial.Length || info.LastWriteTimeUtc != initial.LastWriteUtc)
                {
                    throw new IOException(
                        $"Входной файл изменился во время расчёта: {info.Name}. Запуск не будет опубликован.");
                }
                LasFileMetadata? las = i < lasMetadata.Count ? lasMetadata[i] : null;
                inputs.Add(new
                {
                    Order = i,
                    Role = singleScanPreview ? "PREVIEW" : i == 0 ? "BASE" : "EPOCH",
                    FileName = info.Name,
                    SizeBytes = info.Length,
                    LastWriteUtc = info.LastWriteTimeUtc,
                    Sha256 = ComputeSha256(path),
                    SamplingPercent = las != null && las.DeclaredPointCount > 0
                        ? Math.Round(las.LoadedPointCount * 100.0 / las.DeclaredPointCount, 3)
                        : (double?)null,
                    Las = las
                });
            }

            var outputs = new List<object>();
            string[] outputFiles = Directory.GetFiles(runDirectory)
                .Where(path =>
                {
                    string name = Path.GetFileName(path);
                    return name.Equals("meta.json", StringComparison.OrdinalIgnoreCase)
                        || name.Equals("report.html", StringComparison.OrdinalIgnoreCase)
                        || name.EndsWith(".bin", StringComparison.OrdinalIgnoreCase)
                        || name.StartsWith("grid_diff_epoch_", StringComparison.OrdinalIgnoreCase);
                })
                .OrderBy(Path.GetFileName, StringComparer.OrdinalIgnoreCase)
                .ToArray();

            foreach (string path in outputFiles)
            {
                var info = new FileInfo(path);
                outputs.Add(new
                {
                    FileName = info.Name,
                    SizeBytes = info.Length,
                    Sha256 = ComputeSha256(path)
                });
            }

            var manifest = new
            {
                SchemaVersion = 1,
                RunId = runId,
                RunMode = singleScanPreview ? "SINGLE_SCAN_PREVIEW" : "EPOCH_COMPARISON",
                CreatedUtc = DateTime.UtcNow,
                Application = new
                {
                    Name = "DroneLiDAR",
                    Version = typeof(PipelineRunner).Assembly.GetName().Version?.ToString() ?? "unknown",
                    Runtime = System.Runtime.InteropServices.RuntimeInformation.FrameworkDescription,
                    OperatingSystem = System.Runtime.InteropServices.RuntimeInformation.OSDescription
                },
                Parameters = new
                {
                    VoxelSizeMetres = workspace.VoxelStep,
                    DemCellSizeMetres = singleScanPreview
                        ? (double?)null
                        : Math.Max(0.10f, workspace.VoxelStep * 1.5f),
                    MaxLoadedPointsPerEpoch = maxLoadPoints,
                    MaterialDensityTonPerM3 = project.MaterialDensity,
                    BulkingFactor = project.BulkingFactor,
                    Origin = new { project.OriginX, project.OriginY, project.OriginZ },
                    CoordinateSystemWkt = project.CoordinateSystemWkt,
                    BoundaryIsAutoGenerated = aoi.IsAutoGenerated,
                    Boundary = aoi.Vertices
                },
                Inputs = inputs,
                Outputs = outputs,
                Warnings = warnings
            };

            var options = new JsonSerializerOptions { WriteIndented = true, IncludeFields = true };
            File.WriteAllText(
                Path.Combine(runDirectory, "manifest.json"),
                JsonSerializer.Serialize(manifest, options),
                Encoding.UTF8);
        }

        private static int ComputeSafePointLimit()
        {
            const int absoluteLimit = LidarPipeline.DefaultMaxLoadPoints;
            const int minimumLimit = 1_000_000;
            const long estimatedPeakBytesPerPoint = 200;
            long available = GC.GetGCMemoryInfo().TotalAvailableMemoryBytes;
            if (available <= 0) return absoluteLimit;

            long memoryBudget = Math.Max(512L * 1024 * 1024, available / 4);
            long calculated = memoryBudget / estimatedPeakBytesPerPoint;
            return (int)Math.Clamp(calculated, minimumLimit, absoluteLimit);
        }

        private static void EnsureSufficientDiskSpace(string outputDirectory, int epochCount, int maxLoadPoints)
        {
            string? root = Path.GetPathRoot(Path.GetFullPath(outputDirectory));
            if (string.IsNullOrWhiteSpace(root)) return;

            var drive = new DriveInfo(root);
            long estimatedOutput = checked(
                512L * 1024 * 1024
                + (long)Math.Max(2, epochCount) * maxLoadPoints * 36L);
            if (drive.AvailableFreeSpace < estimatedOutput)
            {
                throw new IOException(
                    $"Недостаточно места для безопасного расчёта: свободно {drive.AvailableFreeSpace / (1024 * 1024):N0} МБ, "
                    + $"требуется ориентировочно {estimatedOutput / (1024 * 1024):N0} МБ.");
            }
        }

        private static string ComputeSha256(string path)
        {
            using var stream = new FileStream(
                path,
                FileMode.Open,
                FileAccess.Read,
                FileShare.Read,
                4 * 1024 * 1024,
                FileOptions.SequentialScan);
            return Convert.ToHexString(SHA256.HashData(stream)).ToLowerInvariant();
        }

        private static List<Vector3> ExtractStableVectors(List<Point3D> points, BoundaryPolygon aoi)
        {
            const int MaxStablePoints = 25_000;
            var queue = new PriorityQueue<(Vector3 Point, uint Hash), long>(MaxStablePoints);
            for (int i = 0; i < points.Count; i++)
            {
                var pt = points[i];
                if (pt.Classification == Point3D.ClassGround && !aoi.IsPointInside(pt.X, pt.Y))
                {
                    OfferStablePoint(queue, new Vector3(pt.X, pt.Y, pt.Z), MaxStablePoints);
                }
            }

            var selected = new List<(Vector3 Point, uint Hash)>(queue.Count);
            while (queue.TryDequeue(out var item, out _)) selected.Add(item);
            selected.Sort((a, b) => a.Hash.CompareTo(b.Hash));

            var result = new List<Vector3>(selected.Count);
            for (int i = 0; i < selected.Count; i++) result.Add(selected[i].Point);
            return result;
        }

        private static void OfferStablePoint(
            PriorityQueue<(Vector3 Point, uint Hash), long> queue,
            Vector3 point,
            int maxCount)
        {
            uint hash = SpatialPointHash(point);
            long priority = -(long)hash;
            if (queue.Count < maxCount)
            {
                queue.Enqueue((point, hash), priority);
                return;
            }

            queue.TryPeek(out _, out long worstPriority);
            if (priority > worstPriority)
            {
                queue.Dequeue();
                queue.Enqueue((point, hash), priority);
            }
        }

        private static uint SpatialPointHash(Vector3 point)
        {
            unchecked
            {
                int x = (int)MathF.Round(point.X * 1000);
                int y = (int)MathF.Round(point.Y * 1000);
                int z = (int)MathF.Round(point.Z * 1000);
                uint hash = 2166136261;
                hash = (hash ^ (uint)x) * 16777619;
                hash = (hash ^ (uint)y) * 16777619;
                return (hash ^ (uint)z) * 16777619;
            }
        }
    }
}