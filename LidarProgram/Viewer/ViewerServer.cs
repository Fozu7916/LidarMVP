using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Net;
using System.Threading;

namespace DroneLiDAR
{
    public static class ViewerServer
    {
        public static void Show(ProjectWorkspace workspace)
        {
            workspace.ActiveResultsDirectory = workspace.FindLatestResultsDirectory();
            if (workspace.ActiveResultsDirectory == null)
            {
                Console.WriteLine("[ОШИБКА] Нет завершённого расчёта. Сначала выполните пункт 5.");
                Thread.Sleep(1400);
                return;
            }

            int port = 8080;
            HttpListener? listener = null;
            string url = "";

            for (; port <= 8085; port++)
            {
                url = $"http://127.0.0.1:{port}/";
                listener = new HttpListener();
                listener.Prefixes.Add(url);
                try
                {
                    listener.Start();
                    break;
                }
                catch
                {
                    listener.Close();
                    listener = null;
                }
            }

            if (listener == null)
            {
                Console.WriteLine("[ОШИБКА] Не удалось занять порт 8080–8085. Закройте другой визуализатор.");
                Thread.Sleep(1400);
                return;
            }

            try
            {
                try { Process.Start(new ProcessStartInfo(url) { UseShellExecute = true }); } catch { }

                Console.WriteLine($"\n[СЕРВЕР] 3D-визуализатор: {url}");
                Console.WriteLine($"[ДАННЫЕ] {workspace.ActiveResultsDirectory}");
                Console.WriteLine("Нажмите клавишу для остановки сервера...");

                bool isRunning = true;
                var activeListener = listener;
                ThreadPool.QueueUserWorkItem(_ =>
                {
                    while (isRunning && activeListener.IsListening)
                    {
                        HttpListenerContext? ctx = null;
                        try
                        {
                            ctx = activeListener.GetContext();
                            string localPath = ctx.Request.Url?.LocalPath.TrimStart('/') ?? string.Empty;
                            if (string.IsNullOrEmpty(localPath)) localPath = "viewer.html";

                            string? fullPath = ResolveStaticFile(workspace, localPath);
                            ctx.Response.AddHeader("X-Content-Type-Options", "nosniff");
                            ctx.Response.AddHeader("Referrer-Policy", "no-referrer");
                            ctx.Response.AddHeader(
                                "Content-Security-Policy",
                                "default-src 'self'; script-src 'self' 'nonce-dronelidar-viewer'; style-src 'self' 'unsafe-inline'; connect-src 'self'; img-src 'self' data:");

                            if (fullPath != null)
                            {
                                var fileInfo = new FileInfo(fullPath);
                                ctx.Response.ContentType = ContentTypeFor(fullPath);
                                ctx.Response.ContentLength64 = fileInfo.Length;
                                using var input = new FileStream(
                                    fullPath,
                                    FileMode.Open,
                                    FileAccess.Read,
                                    FileShare.Read,
                                    1024 * 1024,
                                    FileOptions.SequentialScan);
                                input.CopyTo(ctx.Response.OutputStream, 1024 * 1024);
                            }
                            else
                            {
                                ctx.Response.StatusCode = 404;
                            }
                        }
                        catch (HttpListenerException) when (!isRunning || !activeListener.IsListening) { }
                        catch
                        {
                            if (ctx != null)
                            {
                                try { ctx.Response.StatusCode = 500; } catch { }
                            }
                        }
                        finally
                        {
                            if (ctx != null)
                            {
                                try { ctx.Response.OutputStream.Close(); } catch { }
                            }
                        }
                    }
                });

                Console.ReadKey();
                isRunning = false;
                listener.Stop();
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[ОШИБКА] {ex.Message}");
            }
            finally
            {
                listener.Close();
            }
        }

        private static string? ResolveStaticFile(ProjectWorkspace workspace, string localPath)
        {
            localPath = Uri.UnescapeDataString(localPath)
                .Replace('/', Path.DirectorySeparatorChar)
                .Replace('\\', Path.DirectorySeparatorChar)
                .TrimStart(Path.DirectorySeparatorChar);
            if (string.IsNullOrWhiteSpace(localPath)
                || localPath.Contains("..", StringComparison.Ordinal)
                || Path.IsPathRooted(localPath))
            {
                return null;
            }

            string extension = Path.GetExtension(localPath).ToLowerInvariant();
            string[] allowedExtensions = { ".html", ".js", ".css", ".json", ".csv", ".bin" };
            if (!allowedExtensions.Contains(extension, StringComparer.Ordinal)) return null;

            string? latestResults = workspace.FindLatestResultsDirectory();
            string[] roots = latestResults == null
                ? new[] { AppContext.BaseDirectory }
                : new[] { latestResults, AppContext.BaseDirectory };

            foreach (var root in roots)
            {
                if (string.IsNullOrEmpty(root)) continue;
                string canonicalRoot = Path.GetFullPath(root)
                    .TrimEnd(Path.DirectorySeparatorChar)
                    + Path.DirectorySeparatorChar;
                string full = Path.GetFullPath(Path.Combine(canonicalRoot, localPath));
                if (full.StartsWith(canonicalRoot, StringComparison.OrdinalIgnoreCase)
                    && File.Exists(full))
                {
                    return full;
                }
            }
            return null;
        }

        private static string ContentTypeFor(string path)
        {
            string ext = Path.GetExtension(path).ToLowerInvariant();
            return ext switch
            {
                ".html" => "text/html; charset=utf-8",
                ".js" => "application/javascript; charset=utf-8",
                ".json" => "application/json; charset=utf-8",
                ".csv" => "text/csv; charset=utf-8",
                ".css" => "text/css; charset=utf-8",
                _ => "application/octet-stream"
            };
        }
    }
}