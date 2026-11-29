using System;
using System.IO;
using DroneLiDAR;

namespace LidarRunner
{
    public enum SceneType
    {
        Quarry,
        Warehouse,
        Crater
    }

    internal static class Program
    {
        static int Main(string[] args)
        {
            var workspace = new ProjectWorkspace();
            workspace.EnsureLayout();

            if (args.Length > 0)
            {
                if (args[0].Equals("--selftest", StringComparison.OrdinalIgnoreCase))
                    return RegressionTests.RunSelfTest(workspace);

                if (args[0].Equals("--stress", StringComparison.OrdinalIgnoreCase))
                {
                    int pointCount = 2_000_000;
                    if (args.Length > 1 && int.TryParse(args[1], out int requested))
                        pointCount = Math.Clamp(requested, 100_000, 4_000_000);
                    return RegressionTests.RunStressTest(workspace, pointCount);
                }

                if (args[0].Equals("--run", StringComparison.OrdinalIgnoreCase))
                {
                    if (args.Length <= 1 || !Directory.Exists(args[1]))
                    {
                        Console.Error.WriteLine("Укажите существующий каталог проекта: --run <путь>");
                        return 2;
                    }

                    try
                    {
                        workspace.SetProjectDirectory(args[1]);
                        var files = workspace.ScanInputFiles().files;
                        PipelineRunner.Run(workspace, files, quietMode: true);
                        return 0;
                    }
                    catch (Exception ex)
                    {
                        Console.Error.WriteLine("[ОШИБКА] " + ex.Message);
                        return 1;
                    }
                }
            }

            var menu = new ConsoleMenu(workspace);
            menu.RunLoop();
            return 0;
        }
    }
}