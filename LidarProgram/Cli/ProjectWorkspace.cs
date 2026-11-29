using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using LidarRunner;

namespace DroneLiDAR
{
    public sealed class ProjectWorkspace
    {
        public string WorkDirectory { get; private set; }
        public string? ActiveResultsDirectory { get; set; }
        public float VoxelStep { get; set; } = 0.08f;
        public SceneType SelectedScene { get; set; } = SceneType.Quarry;

        public ProjectWorkspace()
        {
            WorkDirectory = Path.Combine(GetWorkspaceRoot(), "DroneLiDAR", "Workspace");
        }

        public static string GetWorkspaceRoot()
        {
            string root = Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments);
            if (string.IsNullOrWhiteSpace(root))
                root = Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData);
            if (string.IsNullOrWhiteSpace(root))
                root = Path.GetTempPath();
            return root;
        }

        public void SetProjectDirectory(string directory)
        {
            WorkDirectory = Path.GetFullPath(directory);
            ActiveResultsDirectory = null;
            EnsureLayout();
            LidarPipeline.CurrentProject = ProjectConfig.LoadOrCreate(WorkDirectory);
        }

        public string GetInputDirectory() => GetInputDirectory(WorkDirectory);

        public static string GetInputDirectory(string projectDirectory)
        {
            string input = Path.Combine(projectDirectory, "input");
            Directory.CreateDirectory(input);
            return input;
        }

        public string GetResultsRoot() => GetResultsRoot(WorkDirectory);

        public static string GetResultsRoot(string projectDirectory)
        {
            string results = Path.Combine(projectDirectory, "results");
            Directory.CreateDirectory(results);
            return results;
        }

        public void EnsureLayout()
        {
            Directory.CreateDirectory(WorkDirectory);
            GetInputDirectory(WorkDirectory);
            GetResultsRoot(WorkDirectory);
        }

        public (List<string> files, bool isLas) ScanInputFiles() => ScanInputFiles(WorkDirectory);

        public static (List<string> files, bool isLas) ScanInputFiles(string dir)
        {
            if (!Directory.Exists(dir)) return (new List<string>(), false);
            string inputDir = GetInputDirectory(dir);
            var lasFiles = new List<string>(Directory.GetFiles(inputDir, "*.las"));
            lasFiles.AddRange(Directory.GetFiles(inputDir, "*.laz"));
            if (lasFiles.Count == 0 && !inputDir.Equals(dir, StringComparison.OrdinalIgnoreCase))
            {
                lasFiles.AddRange(Directory.GetFiles(dir, "*.las"));
                lasFiles.AddRange(Directory.GetFiles(dir, "*.laz"));
            }
            lasFiles.Sort(CompareFileNamesNaturally);
            if (lasFiles.Count > 0) return (lasFiles, true);

            var plyFiles = new List<string>(Directory.GetFiles(inputDir, "*.ply"));
            if (plyFiles.Count == 0 && !inputDir.Equals(dir, StringComparison.OrdinalIgnoreCase))
                plyFiles.AddRange(Directory.GetFiles(dir, "*.ply"));
            plyFiles.Sort(CompareFileNamesNaturally);
            return (plyFiles, false);
        }

        public string? FindLatestResultsDirectory()
        {
            if (!string.IsNullOrWhiteSpace(ActiveResultsDirectory)
                && Directory.Exists(ActiveResultsDirectory)
                && File.Exists(Path.Combine(ActiveResultsDirectory, "meta.json")))
            {
                return ActiveResultsDirectory;
            }

            string root = GetResultsRoot();
            ActiveResultsDirectory = Directory.GetDirectories(root)
                .Where(dir => !Path.GetFileName(dir).StartsWith(".inprogress-", StringComparison.OrdinalIgnoreCase)
                    && File.Exists(Path.Combine(dir, "meta.json")))
                .OrderByDescending(Path.GetFileName, StringComparer.OrdinalIgnoreCase)
                .FirstOrDefault();
            return ActiveResultsDirectory;
        }

        public void ResetProjectState()
        {
            TryDelete(Path.Combine(WorkDirectory, "project.json"));
            TryDelete(Path.Combine(WorkDirectory, "boundary.json"));
            LidarPipeline.CurrentProject = new ProjectConfig();
        }

        public static void TryDelete(string path)
        {
            try { if (File.Exists(path)) File.Delete(path); } catch { }
        }

        public static int CompareFileNamesNaturally(string left, string right)
        {
            string a = Path.GetFileName(left);
            string b = Path.GetFileName(right);
            int ia = 0, ib = 0;
            while (ia < a.Length && ib < b.Length)
            {
                if (char.IsDigit(a[ia]) && char.IsDigit(b[ib]))
                {
                    long na = 0, nb = 0;
                    while (ia < a.Length && char.IsDigit(a[ia]))
                    {
                        na = Math.Min(long.MaxValue / 10, na) * 10 + (a[ia++] - '0');
                    }
                    while (ib < b.Length && char.IsDigit(b[ib]))
                    {
                        nb = Math.Min(long.MaxValue / 10, nb) * 10 + (b[ib++] - '0');
                    }
                    int numberComparison = na.CompareTo(nb);
                    if (numberComparison != 0) return numberComparison;
                    continue;
                }

                int charComparison = char.ToUpperInvariant(a[ia]).CompareTo(char.ToUpperInvariant(b[ib]));
                if (charComparison != 0) return charComparison;
                ia++;
                ib++;
            }
            return a.Length.CompareTo(b.Length);
        }

        public static string SceneLabel(SceneType scene) => scene switch
        {
            SceneType.Warehouse => "Открытый склад / штабеля",
            SceneType.Crater => "Строительный котлован",
            _ => "Карьер / выемка"
        };
    }
}