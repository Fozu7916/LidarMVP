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
        private sealed record PipelineRunOptions(
            string RunId,
            string RunDirectory,
            string FinalRunDirectory,
            string ResultsRoot,
            string ConfigDirectory,
            bool SingleScanPreview,
            bool QuietMode,
            int MaxLoadPoints,
            float VoxelStep,
            float DemCellSize);

        private sealed class PipelineRunContext
        {
            public ProjectConfig Project { get; set; } = new ProjectConfig();
            public BoundaryPolygon? Aoi { get; set; }
            public List<Vector3>? StableBaseVectors { get; set; }
            public List<Point3D>? BaseCloud { get; set; }
            public List<object> MetaEpochs { get; } = new List<object>();
            public List<EpochReportData> ReportEpochs { get; } = new List<EpochReportData>();
            public List<LasFileMetadata> LasMetadata { get; } = new List<LasFileMetadata>();
            public List<string> Warnings { get; } = new List<string>();
        }

        private sealed record EpochProcessResult(
            int Index,
            string StageType,
            string StageTitle,
            string FileName,
            int SourcePointCount,
            CloudViews Views,
            VolumeBalance Balance,
            string RegistrationMode,
            float? IcpErrorMetres);

        public static void Run(
            ProjectWorkspace workspace,
            List<string> inputFiles,
            bool singleScanPreview = false,
            bool quietMode = false)
        {
            Console.WriteLine(singleScanPreview
                ? "\n=== ОДИНОЧНЫЙ ПРОСМОТР: LAS/LAZ → классификация → RAW/CLEAN ==="
                : "\n=== КОНВЕЙЕР: чтение LAS/LAZ → классификация → объёмы ===");

            ValidateInputCount(inputFiles, singleScanPreview);

            Stopwatch globalSw = Stopwatch.StartNew();
            PipelineRunOptions options = CreateRunOptions(workspace, inputFiles, singleScanPreview, quietMode);
            var inputSnapshots = CaptureInputSnapshots(inputFiles);
            var context = CreateInitialContext(workspace, options);

            Console.WriteLine($"  [Ресурсы] лимит загрузки одной эпохи: {options.MaxLoadPoints:N0} точек");

            for (int i = 0; i < inputFiles.Count; i++)
            {
                EpochProcessResult? epochResult = ProcessEpoch(
                    i,
                    inputFiles[i],
                    options,
                    context);
                if (epochResult != null)
                {
                    ExportAndRecordEpoch(epochResult, options, context);
                }
            }

            if (context.Aoi == null)
                context.Aoi = BoundaryPolygon.CreateCircle(12.0f);

            int minimumProcessedFiles = singleScanPreview ? 1 : 2;
            if (context.ReportEpochs.Count != inputFiles.Count || context.ReportEpochs.Count < minimumProcessedFiles)
            {
                throw new InvalidDataException(
                    $"Результат не опубликован: обработано файлов {context.ReportEpochs.Count} из {inputFiles.Count}; "
                    + $"требуется минимум {minimumProcessedFiles}.");
            }

            FinalizeRunArtifacts(workspace, inputFiles, inputSnapshots, options, context);

            globalSw.Stop();
            Console.WriteLine($"\n[ИТОГ] {(singleScanPreview ? "Предпросмотр" : "Расчёт")} завершён за {globalSw.ElapsedMilliseconds} мс.");
            Console.WriteLine($"       Папка результата: {options.FinalRunDirectory}");
            Console.WriteLine($"       Отчёт: {Path.Combine(options.FinalRunDirectory, "report.html")}");
            Console.WriteLine(singleScanPreview
                ? "       Визуализация: пункт 6, слоты «До фильтрации» и «После фильтрации»."
                : "       Визуализация: пункт 6. Сканы обрабатываются в порядке естественной сортировки имён, первый = базис.");
        }

        private static void ValidateInputCount(List<string> inputFiles, bool singleScanPreview)
        {
            if ((!singleScanPreview && inputFiles.Count < 2)
                || (singleScanPreview && inputFiles.Count != 1))
            {
                throw new InvalidDataException(
                    singleScanPreview
                        ? $"Для одиночного просмотра нужен ровно один файл, найдено: {inputFiles.Count}."
                        : $"Для расчёта нужны минимум две эпохи (базис и повторная съёмка), найдено: {inputFiles.Count}.");
            }
        }

        private static PipelineRunOptions CreateRunOptions(
            ProjectWorkspace workspace,
            List<string> inputFiles,
            bool singleScanPreview,
            bool quietMode)
        {
            string runId = DateTime.UtcNow.ToString("yyyyMMddTHHmmssZ", CultureInfo.InvariantCulture)
                + "-" + Guid.NewGuid().ToString("N")[..8];
            string resultsRoot = workspace.GetResultsRoot();
            string runDirectory = Path.Combine(resultsRoot, ".inprogress-" + runId);
            string finalRunDirectory = Path.Combine(resultsRoot, runId);
            Directory.CreateDirectory(runDirectory);

            int maxLoadPoints = ComputeSafePointLimit();
            EnsureSufficientDiskSpace(runDirectory, inputFiles.Count, maxLoadPoints);

            string configDirectory = singleScanPreview ? runDirectory : workspace.WorkDirectory;
            float demCellSize = Math.Max(0.10f, workspace.VoxelStep * 1.5f);

            return new PipelineRunOptions(
                RunId: runId,
                RunDirectory: runDirectory,
                FinalRunDirectory: finalRunDirectory,
                ResultsRoot: resultsRoot,
                ConfigDirectory: configDirectory,
                SingleScanPreview: singleScanPreview,
                QuietMode: quietMode,
                MaxLoadPoints: maxLoadPoints,
                VoxelStep: workspace.VoxelStep,
                DemCellSize: demCellSize);
        }

        private static Dictionary<string, (long Length, DateTime LastWriteUtc)> CaptureInputSnapshots(List<string> inputFiles)
        {
            return inputFiles.ToDictionary(
                path => Path.GetFullPath(path),
                path =>
                {
                    var info = new FileInfo(path);
                    return (info.Length, info.LastWriteTimeUtc);
                },
                StringComparer.OrdinalIgnoreCase);
        }

        private static PipelineRunContext CreateInitialContext(ProjectWorkspace workspace, PipelineRunOptions options)
        {
            var baseProject = ProjectConfig.LoadOrCreate(workspace.WorkDirectory);
            var activeProject = options.SingleScanPreview
                ? new ProjectConfig
                {
                    MaterialDensity = baseProject.MaterialDensity,
                    BulkingFactor = baseProject.BulkingFactor,
                    SensorInfo = baseProject.SensorInfo,
                    CoordinateSystemInfo = baseProject.CoordinateSystemInfo
                }
                : baseProject.Clone();

            var context = new PipelineRunContext
            {
                Project = activeProject,
                Aoi = options.SingleScanPreview
                    ? null
                    : BoundaryPolygon.TryLoad(workspace.WorkDirectory, activeProject)
            };

            if (options.SingleScanPreview)
            {
                context.Warnings.Add(
                    "Одиночный просмотр: объёмы, покрытие, RMS и совместимость эпох не рассчитывались.");
            }

            return context;
        }

        private static EpochProcessResult? ProcessEpoch(
            int index,
            string currentFile,
            PipelineRunOptions options,
            PipelineRunContext context)
        {
            bool isBase = index == 0;
            string stageType = options.SingleScanPreview ? "PREVIEW" : isBase ? "BASE" : "PROGRESS";
            string stageTitle = options.SingleScanPreview
                ? "Одиночный скан"
                : isBase
                    ? "Скан 1: Базисный горизонт"
                    : $"Скан {index + 1}: Мониторинг #{index}";

            Console.WriteLine($"\n--- {stageTitle.ToUpper()} ({Path.GetFileName(currentFile)}) ---");

            List<Point3D> rawPoints;
            try
            {
                Stopwatch readSw = Stopwatch.StartNew();
                ScanLoadResult loadResult = PointCloudLoader.Load(
                    currentFile,
                    options.ConfigDirectory,
                    projectContext: context.Project,
                    persistProjectChanges: !options.SingleScanPreview,
                    maxPoints: options.MaxLoadPoints);
                rawPoints = loadResult.Points;
                context.Project = loadResult.Project;
                context.LasMetadata.Add(loadResult.Metadata);
                readSw.Stop();

                string inputFormat = Path.GetExtension(currentFile).TrimStart('.').ToUpperInvariant();
                Console.WriteLine($"  [Чтение {inputFormat}]: {readSw.ElapsedMilliseconds} мс | Точек: {rawPoints.Count:N0}");
            }
            catch (Exception ex)
            {
                Console.WriteLine($"  [ОШИБКА чтения] {ex.Message}");
                return null;
            }

            if (rawPoints.Count == 0)
            {
                Console.WriteLine("  [ПРОПУСК] Пустое облако.");
                return null;
            }
            int sourcePointCount = rawPoints.Count;

            if (context.Aoi == null)
            {
                context.Aoi = BoundaryPolygon.CreateInsetFromCloud(rawPoints);
                if (!options.SingleScanPreview)
                    context.Aoi.Save(options.ConfigDirectory);
                Console.WriteLine($"  [AOI] Контур рассчитан по первому скану ({context.Aoi.Vertices.Count} вершин).");
            }
            else if (index == 0)
            {
                Console.WriteLine($"  [AOI] Загружен контур расчётной зоны ({context.Aoi.Vertices.Count} вершин).");
            }

            Stopwatch filterSw = Stopwatch.StartNew();
            var classifiedPoints = MathApparatus.ClassifyGroundAndObjects(rawPoints, gridCellSize: 0.5f, heightThreshold: 0.25f);
            rawPoints = null!;
            filterSw.Stop();
            Console.WriteLine($"  [Классификация рельефа / техники]: {filterSw.ElapsedMilliseconds} мс");

            var (masterCloud, registrationMode, icpErrorMetres) = RegisterEpochCloud(
                index,
                isBase,
                classifiedPoints,
                context);

            float? voxelLeaf = options.SingleScanPreview ? null : options.VoxelStep;
            CloudViews views = VoxelProcessor.BuildCloudViews(masterCloud, voxelLeaf);
            Console.WriteLine(
                $"  [Фильтр]: удалено техники {views.MachineryRemoved:N0} | "
                + $"растительности {views.VegetationRemoved:N0} | экспорт {views.Clean.Count:N0}");

            VolumeBalance balance = EvaluateEpochBalance(
                index,
                isBase,
                views,
                options,
                context);

            return new EpochProcessResult(
                Index: index,
                StageType: stageType,
                StageTitle: stageTitle,
                FileName: Path.GetFileName(currentFile),
                SourcePointCount: sourcePointCount,
                Views: views,
                Balance: balance,
                RegistrationMode: registrationMode,
                IcpErrorMetres: icpErrorMetres);
        }

        private static (List<Point3D> Cloud, string Mode, float? IcpError) RegisterEpochCloud(
            int index,
            bool isBase,
            List<Point3D> classifiedPoints,
            PipelineRunContext context)
        {
            string registrationMode = isBase ? "BASE" : "DIRECT_RTK";
            float? icpErrorMetres = null;
            if (context.StableBaseVectors == null || context.Aoi == null)
                return (classifiedPoints, registrationMode, icpErrorMetres);

            Stopwatch icpSw = Stopwatch.StartNew();
            var stableCurrentVectors = ExtractStableVectors(classifiedPoints, context.Aoi);
            var (icpTransform, error, isReliable) = MathApparatus.AlignCloudsICP(
                stableCurrentVectors, context.StableBaseVectors, 8, maxAllowedShift: 0.35f);

            List<Point3D> resultCloud;
            if (isReliable)
            {
                registrationMode = "ICP_STABLE_ZONE";
                icpErrorMetres = error;
                resultCloud = new List<Point3D>(classifiedPoints.Count);
                for (int j = 0; j < classifiedPoints.Count; j++)
                {
                    var p = classifiedPoints[j];
                    var v = Vector3.Transform(new Vector3(p.X, p.Y, p.Z), icpTransform);
                    resultCloud.Add(new Point3D(v.X, v.Y, v.Z, p.R, p.G, p.B, p.Classification, p.ReturnInfo));
                }
                Console.WriteLine($"  [Опорный ICP]: сшито ({icpSw.ElapsedMilliseconds} мс), невязка: {error:F4} м");
            }
            else
            {
                string detail = float.IsFinite(error) ? $"невязка {error:F3} м" : "недостаточно надёжных соответствий";
                Console.WriteLine($"  [RTK-контроль]: ICP отклонён ({detail}). Сохранена прямая RTK-привязка.");
                context.Warnings.Add(
                    $"Эпоха {index}: ICP по стабильной зоне отклонён ({detail}); использована прямая RTK-привязка.");
                resultCloud = classifiedPoints;
            }
            icpSw.Stop();
            return (resultCloud, registrationMode, icpErrorMetres);
        }

        private static VolumeBalance EvaluateEpochBalance(
            int index,
            bool isBase,
            CloudViews views,
            PipelineRunOptions options,
            PipelineRunContext context)
        {
            var balance = new VolumeBalance(
                0, 0, 0, 0, 0,
                context.Project.MaterialDensity,
                context.Project.BulkingFactor,
                double.NaN);

            if (isBase)
            {
                if (!options.SingleScanPreview && context.Aoi != null)
                {
                    context.BaseCloud = views.Analysis;
                    context.StableBaseVectors = ExtractStableVectors(views.Analysis, context.Aoi);
                    if (context.StableBaseVectors.Count < 300)
                    {
                        context.Warnings.Add(
                            "Вне AOI найдено менее 300 стабильных точек ground; защитная ICP-регистрация недоступна.");
                    }
                    Console.WriteLine("  [Базис] Зафиксирован. Последующие сканы сравниваются с ним.");
                }
                else
                {
                    Console.WriteLine("  [Просмотр] Подготовлены независимые версии RAW и CLEAN.");
                }
                return balance;
            }

            if (context.BaseCloud != null)
            {
                string gridCsvPath = Path.Combine(options.RunDirectory, $"grid_diff_epoch_{index}.csv");
                balance = MathApparatus.CalculateVolumeBalance(
                    context.BaseCloud,
                    views.Analysis,
                    options.DemCellSize,
                    context.Aoi,
                    context.Project.MaterialDensity,
                    context.Project.BulkingFactor,
                    filterMachinery: false,
                    exportGridCsv: gridCsvPath);
            }

            string rmsText = double.IsFinite(balance.RmseElevation)
                ? $"{balance.RmseElevation:F3} м"
                : "не оценено";
            if (!options.SingleScanPreview)
                Console.WriteLine($"  [Объёмы]: выемка +{balance.CutVolume:N2} м³ ({balance.MaterialWeightTon:N1} т) | насыпь {balance.FillVolume:N2} м³ | RMS стабильной зоны {rmsText}");

            if (balance.CoveragePercent < 50.0)
            {
                throw new InvalidDataException(
                    $"Эпоха {index}: покрытие DEM {balance.CoveragePercent:F1}% ниже аварийного порога 50%. "
                    + "Проверьте перекрытие, AOI и систему координат.");
            }
            if (double.IsFinite(balance.RmseElevation) && balance.RmseElevation > 0.25)
            {
                throw new InvalidDataException(
                    $"Эпоха {index}: RMS стабильной зоны {balance.RmseElevation:F3} м превышает аварийный порог 0,25 м.");
            }
            if (double.IsFinite(balance.RmseElevation) && balance.RmseElevation > 0.08)
            {
                string warning = $"Эпоха {index}: RMS стабильной зоны выше 0,08 м.";
                context.Warnings.Add(warning);
                Console.WriteLine($"  [ВНИМАНИЕ] {warning}");
            }
            if (!double.IsFinite(balance.RmseElevation))
                context.Warnings.Add($"Эпоха {index}: RMS стабильной зоны не оценён — недостаточно валидных ячеек вне AOI.");
            if (balance.CoveragePercent < 90.0)
                context.Warnings.Add($"Эпоха {index}: покрытие валидными DEM-ячейками {balance.CoveragePercent:F1}%.");

            return balance;
        }

        private static void ExportAndRecordEpoch(
            EpochProcessResult result,
            PipelineRunOptions options,
            PipelineRunContext context)
        {
            int i = result.Index;
            string rawBinFile = $"epoch_{i}_raw.bin";
            string cleanBinFile = $"epoch_{i}_clean.bin";
            ViewerExporter.ExportToBinary(result.Views.Raw, Path.Combine(options.RunDirectory, rawBinFile));
            ViewerExporter.ExportToBinary(result.Views.Clean, Path.Combine(options.RunDirectory, cleanBinFile));
            var rawOctree = ViewerExporter.BuildAndExportOctreeLOD(
                result.Views.Raw, options.RunDirectory, $"epoch_{i}_raw", maxPointsPerNode: 60000);
            var cleanOctree = ViewerExporter.BuildAndExportOctreeLOD(
                result.Views.Clean, options.RunDirectory, $"epoch_{i}_clean", maxPointsPerNode: 60000);

            VolumeBalance balance = result.Balance;
            context.MetaEpochs.Add(new
            {
                Id = i,
                StageType = result.StageType,
                Title = result.StageTitle,
                Views = new object[]
                {
                    new
                    {
                        Kind = "RAW",
                        Title = $"{result.StageTitle}: До фильтрации",
                        BinFile = rawBinFile,
                        Octree = rawOctree,
                        PointCount = result.Views.Raw.Count
                    },
                    new
                    {
                        Kind = "CLEAN",
                        Title = $"{result.StageTitle}: После фильтрации",
                        BinFile = cleanBinFile,
                        Octree = cleanOctree,
                        PointCount = result.Views.Clean.Count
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
                SourcePointCount = result.SourcePointCount,
                ExportPointCount = result.Views.Clean.Count,
                RegistrationMode = result.RegistrationMode,
                IcpErrorMetres = result.IcpErrorMetres.HasValue
                    ? Math.Round(result.IcpErrorMetres.Value, 4)
                    : (double?)null,
                MachineryRemoved = result.Views.MachineryRemoved,
                VegetationRemoved = result.Views.VegetationRemoved
            });

            context.ReportEpochs.Add(new EpochReportData
            {
                Id = i,
                Title = result.StageTitle,
                FileName = result.FileName,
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
                SourcePointCount = result.SourcePointCount,
                ExportPointCount = result.Views.Clean.Count,
                MachineryRemoved = result.Views.MachineryRemoved,
                VegetationRemoved = result.Views.VegetationRemoved
            });
        }

        private static void FinalizeRunArtifacts(
            ProjectWorkspace workspace,
            List<string> inputFiles,
            Dictionary<string, (long Length, DateTime LastWriteUtc)> inputSnapshots,
            PipelineRunOptions options,
            PipelineRunContext context)
        {
            BoundaryPolygon aoi = context.Aoi ?? BoundaryPolygon.CreateCircle(12.0f);

            if (aoi.IsAutoGenerated)
                context.Warnings.Add("AOI создан автоматически и должен быть проверен оператором.");
            int filesWithoutWkt = context.LasMetadata.Count(m => string.IsNullOrWhiteSpace(m.CoordinateSystemWkt));
            if (filesWithoutWkt > 0)
            {
                context.Warnings.Add(
                    $"CRS/WKT отсутствует в {filesWithoutWkt} из {context.LasMetadata.Count} входных LAS/LAZ; совместимость систем координат не доказана.");
            }
            int filesWithoutRgb = context.LasMetadata.Count(m => !m.HasRgb);
            if (filesWithoutRgb > 0)
            {
                context.Warnings.Add(
                    $"RGB отсутствует в {filesWithoutRgb} из {context.LasMetadata.Count} входных LAS/LAZ; "
                    + "распознавание немаркированной техники не подтверждено. Требуется входной класс 64 или ручная проверка RAW/CLEAN.");
            }

            var metaData = new
            {
                SchemaVersion = 2,
                RunId = options.RunId,
                RunMode = options.SingleScanPreview ? "SINGLE_SCAN_PREVIEW" : "EPOCH_COMPARISON",
                Scene = workspace.SelectedScene.ToString(),
                Sensor = context.Project.SensorInfo,
                Boundary = aoi.Vertices,
                BoundaryIsAutoGenerated = aoi.IsAutoGenerated,
                BaseFile = inputFiles.Count > 0 ? Path.GetFileName(inputFiles[0]) : string.Empty,
                Epochs = context.MetaEpochs
            };

            var jsonOptions = new JsonSerializerOptions { WriteIndented = true, IncludeFields = true };
            File.WriteAllText(Path.Combine(options.RunDirectory, "meta.json"), JsonSerializer.Serialize(metaData, jsonOptions));

            ReportGenerator.GenerateHtmlReport(
                Path.Combine(options.RunDirectory, "report.html"),
                ProjectWorkspace.SceneLabel(workspace.SelectedScene),
                context.Project,
                context.ReportEpochs,
                options.RunId,
                aoi.IsAutoGenerated,
                context.Warnings,
                options.SingleScanPreview);

            Console.WriteLine("  [Контроль] Вычисление SHA-256 входных и выходных файлов...");
            WriteRunManifest(
                options.RunDirectory,
                options.RunId,
                options.VoxelStep,
                options.DemCellSize,
                options.MaxLoadPoints,
                options.SingleScanPreview,
                inputFiles,
                inputSnapshots,
                context.Project,
                aoi,
                context.LasMetadata,
                context.Warnings);

            Directory.Move(options.RunDirectory, options.FinalRunDirectory);
            workspace.ActiveResultsDirectory = options.FinalRunDirectory;
            File.WriteAllText(
                Path.Combine(options.ResultsRoot, "latest.json"),
                JsonSerializer.Serialize(new
                {
                    RunId = options.RunId,
                    RelativePath = options.RunId,
                    CompletedUtc = DateTime.UtcNow
                }, jsonOptions),
                Encoding.UTF8);
        }

        private static void WriteRunManifest(
            string runDirectory,
            string runId,
            float voxelStep,
            float demCellSize,
            int maxLoadPoints,
            bool singleScanPreview,
            List<string> inputFiles,
            Dictionary<string, (long Length, DateTime LastWriteUtc)> inputSnapshots,
            ProjectConfig project,
            BoundaryPolygon aoi,
            List<LasFileMetadata> lasMetadata,
            List<string> warnings)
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
                    VoxelSizeMetres = voxelStep,
                    DemCellSizeMetres = singleScanPreview ? (double?)null : demCellSize,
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
            const int absoluteLimit = PointCloudLoader.DefaultMaxLoadPoints;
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
