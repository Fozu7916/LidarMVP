using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Threading;
using LidarRunner;

namespace DroneLiDAR
{
    public sealed class ConsoleMenu
    {
        private readonly ProjectWorkspace _workspace;

        public ConsoleMenu(ProjectWorkspace workspace)
        {
            _workspace = workspace;
        }

        public void RunLoop()
        {
            while (true)
            {
                var (files, isLas) = _workspace.ScanInputFiles();
                var proj = ProjectConfig.LoadOrCreate(_workspace.WorkDirectory);

                Console.Clear();
                Console.WriteLine("==========================================================");
                Console.WriteLine("   DroneLiDAR  |  БПЛА RTK + LiDAR                       ");
                Console.WriteLine("   Экспресс-аудит земляных масс по данным БПЛА-LiDAR      ");
                Console.WriteLine("==========================================================");
                Console.WriteLine($" [ Проект       ]: {_workspace.WorkDirectory}");
                Console.WriteLine($" [ Входные LAS/LAZ]: {_workspace.GetInputDirectory()}");
                string? latestRun = _workspace.FindLatestResultsDirectory();
                Console.WriteLine($" [ Результаты   ]: {(latestRun ?? "расчётов пока нет")}");
                Console.WriteLine($" [ Базис СК     ]: {(proj.IsInitialized ? $"X: {proj.OriginX:F2}, Y: {proj.OriginY:F2}, Z: {proj.OriginZ:F2}" : "Фиксируется по первому скану")}");
                Console.WriteLine($" [ Воксель / DEM]: {_workspace.VoxelStep:F3} м / {Math.Max(0.10f, _workspace.VoxelStep * 1.5f):F2} м");
                Console.WriteLine($" [ Тип объекта  ]: {ProjectWorkspace.SceneLabel(_workspace.SelectedScene)}");
                Console.WriteLine($" [ Плотность /Кр]: {proj.MaterialDensity:F2} т/м³ | Кр = {proj.BulkingFactor:F2}");

                if (files.Count > 0)
                {
                    Console.WriteLine($" [ Сканов       ]: {files.Count} шт. ({(isLas ? "LAS/LAZ 1.2–1.4" : "PLY")})  первый файл = базис");
                    int shown = Math.Min(files.Count, 6);
                    for (int i = 0; i < shown; i++)
                    {
                        string mark = i == 0 ? "БАЗИС" : $"#{i}";
                        Console.WriteLine($"     {mark,-6} {Path.GetFileName(files[i])}");
                    }
                    if (files.Count > shown)
                        Console.WriteLine($"     ... ещё {files.Count - shown}");
                }
                else
                {
                    Console.WriteLine(" [ Статус       ]: Файлов нет. Можно сгенерировать тестовые эпохи.");
                }

                Console.WriteLine("----------------------------------------------------------");
                Console.WriteLine(" 1. Задать путь к рабочему каталогу");
                Console.WriteLine(" 2. Настроить параметры грунта (плотность, Кр, воксель)");
                Console.WriteLine(" 3. Выбрать тип объекта");
                Console.WriteLine(" 4. Сгенерировать эпохи (эмуляция полётов БПЛА с LiDAR)");
                Console.WriteLine(" 5. [РАСЧЁТ] Полный цикл: классификация + объёмы + отчёт");
                Console.WriteLine(" 6. Локальный 3D-визуализатор (http://127.0.0.1:8080–8085)");
                Console.WriteLine(" 7. Открыть маркшейдерский протокол (HTML / PDF)");
                Console.WriteLine(" 8. Сбросить геодезический базис проекта");
                Console.WriteLine(" 9. Выход");
                Console.WriteLine(" 0. [ПРОСМОТР] Один LAS/LAZ: RAW и CLEAN без сравнения");
                Console.WriteLine("==========================================================");
                Console.Write(" Выберите пункт: ");

                var key = Console.ReadKey(true);
                Console.WriteLine();

                switch (key.Key)
                {
                    case ConsoleKey.D1: ConfigureDirectory(); break;
                    case ConsoleKey.D2: ConfigureParameters(); break;
                    case ConsoleKey.D3: SelectSceneType(); break;
                    case ConsoleKey.D4: GenerateCustomEpochs(); break;
                    case ConsoleKey.D5:
                        try
                        {
                            PipelineRunner.Run(_workspace, files);
                        }
                        catch (Exception ex)
                        {
                            Console.WriteLine("[ОШИБКА] Расчёт не опубликован: " + ex.Message);
                        }
                        Console.WriteLine("\nНажмите любую клавишу для продолжения...");
                        Console.ReadKey();
                        break;
                    case ConsoleKey.D6: ViewerServer.Show(_workspace); break;
                    case ConsoleKey.D7:
                        string? resultDirectory = _workspace.FindLatestResultsDirectory();
                        string repPath = resultDirectory == null
                            ? string.Empty
                            : Path.Combine(resultDirectory, "report.html");
                        if (File.Exists(repPath))
                        {
                            try { Process.Start(new ProcessStartInfo(repPath) { UseShellExecute = true }); } catch { }
                        }
                        else
                        {
                            Console.WriteLine("[ОШИБКА] Протокол не найден. Сначала выполните расчёт (пункт 5).");
                            PauseBrief();
                        }
                        break;
                    case ConsoleKey.D8:
                        _workspace.ResetProjectState();
                        Console.WriteLine("[ИНФО] Базис проекта сброшен.");
                        PauseBrief();
                        break;
                    case ConsoleKey.D9: return;
                    case ConsoleKey.D0: RunSingleScanPreviewMenu(files); break;
                }
            }
        }

        private void RunSingleScanPreviewMenu(List<string> files)
        {
            if (files.Count == 0)
            {
                Console.WriteLine("[ОШИБКА] В каталоге input нет LAS/LAZ.");
                PauseBrief();
                return;
            }

            Console.Clear();
            Console.WriteLine("=== ОДИНОЧНЫЙ ПРОСМОТР LAS/LAZ ===");
            for (int i = 0; i < files.Count; i++)
                Console.WriteLine($" {i + 1,3}. {Path.GetFileName(files[i])}");
            Console.Write("\nНомер файла [Enter — отмена]: ");
            string? input = Console.ReadLine();
            if (string.IsNullOrWhiteSpace(input)) return;
            if (!int.TryParse(input, out int selected) || selected < 1 || selected > files.Count)
            {
                Console.WriteLine("[ОШИБКА] Неверный номер файла.");
                PauseBrief();
                return;
            }

            try
            {
                PipelineRunner.Run(_workspace, new List<string> { files[selected - 1] }, singleScanPreview: true);
                Console.WriteLine("\nФайл подготовлен. Откройте пункт 6 и переключайте RAW/CLEAN.");
            }
            catch (Exception ex)
            {
                Console.WriteLine("[ОШИБКА] Предпросмотр не опубликован: " + ex.Message);
            }
            Console.WriteLine("\nНажмите любую клавишу для продолжения...");
            Console.ReadKey();
        }

        private void ConfigureDirectory()
        {
            Console.Clear();
            Console.Write("Введите путь к каталогу проекта [Enter — текущий]: ");
            string? dir = Console.ReadLine()?.Trim().Trim('"');
            if (!string.IsNullOrEmpty(dir))
            {
                try
                {
                    _workspace.SetProjectDirectory(dir);
                }
                catch (Exception ex)
                {
                    Console.WriteLine("[ОШИБКА] Не удалось открыть каталог проекта: " + ex.Message);
                    PauseBrief();
                }
            }
        }

        private void ConfigureParameters()
        {
            Console.Clear();
            var proj = ProjectConfig.LoadOrCreate(_workspace.WorkDirectory);
            Console.WriteLine("Настройка физико-механических параметров:");
            Console.Write($"Плотность породы в целике (т/м3) [{proj.MaterialDensity:F2}]: ");
            if (TryParseFloat(Console.ReadLine(), out float d) && d > 0)
                proj.MaterialDensity = d;

            Console.Write($"Коэффициент разрыхления Кр [{proj.BulkingFactor:F2}]: ");
            if (TryParseFloat(Console.ReadLine(), out float b) && b >= 1.0f)
                proj.BulkingFactor = b;

            Console.Write($"Шаг вокселя сетки (м) [{_workspace.VoxelStep:F3}]: ");
            if (TryParseFloat(Console.ReadLine(), out float v) && v > 0)
                _workspace.VoxelStep = v;

            proj.Save(_workspace.WorkDirectory);
        }

        private void SelectSceneType()
        {
            Console.Clear();
            Console.WriteLine("Выберите тип инспектируемого объекта:");
            Console.WriteLine(" 1. Карьерная выемка");
            Console.WriteLine(" 2. Открытый склад / штабеля");
            Console.WriteLine(" 3. Строительный котлован");
            Console.Write("Выбор: ");
            var k = Console.ReadKey(true);
            switch (k.Key)
            {
                case ConsoleKey.D1: _workspace.SelectedScene = SceneType.Quarry; break;
                case ConsoleKey.D2: _workspace.SelectedScene = SceneType.Warehouse; break;
                case ConsoleKey.D3: _workspace.SelectedScene = SceneType.Crater; break;
            }
        }

        private void GenerateCustomEpochs()
        {
            Console.Clear();
            Console.WriteLine($"Эмуляция полётов БПЛА для объекта: {ProjectWorkspace.SceneLabel(_workspace.SelectedScene)}");
            Console.Write("Количество циклов мониторинга (по умолчанию 3): ");
            int nStages = 3;
            string? input = Console.ReadLine();
            if (int.TryParse(input, out int parsed) && parsed > 0) nStages = parsed;

            SyntheticScenes.GenerateEpochs(_workspace, _workspace.SelectedScene, nStages);
            Console.WriteLine("\n[УСПЕХ] Облака записаны как LAS 1.4 (формат точки 7 с RGB).");
            Console.WriteLine("Порядок обработки: по имени файла, первый = базис.");
            Console.ReadKey();
        }

        private static bool TryParseFloat(string? raw, out float value)
        {
            value = 0;
            if (string.IsNullOrWhiteSpace(raw)) return false;
            raw = raw.Trim().Replace(',', '.');
            return float.TryParse(raw, NumberStyles.Float, CultureInfo.InvariantCulture, out value);
        }

        private static void PauseBrief() => Thread.Sleep(1400);
    }
}
