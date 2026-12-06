using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Management;
using System.Net;
using System.Text;
using System.Threading;
using System.Windows.Forms;
using Microsoft.Web.WebView2.Core;
using Microsoft.Web.WebView2.WinForms;

internal sealed class PanelForm : Form
{
    readonly WebView2 view;
    readonly HttpListener listener;
    readonly int port;
    readonly string root;
    readonly string htmlPath;

    PanelForm(int listenPort)
    {
        port = listenPort;
        root = Path.GetFullPath(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, ".."));
        htmlPath = Path.Combine(root, "plugins", "robot_windows", "mavic_panel", "mavic_panel.html");
        listener = new HttpListener();
        listener.Prefixes.Add("http://127.0.0.1:" + port + "/");
        Text = "Панель БПЛА";
        StartPosition = FormStartPosition.CenterScreen;
        var area = Screen.PrimaryScreen.WorkingArea;
        Width = 520;
        Height = Math.Min(980, area.Height - 40);
        MinimumSize = new System.Drawing.Size(420, 640);
        BackColor = System.Drawing.Color.FromArgb(12, 20, 16);
        view = new WebView2();
        view.Dock = DockStyle.Fill;
        Controls.Add(view);
        Load += OnLoad;
        FormClosed += OnClosed;
    }

    async void OnLoad(object sender, EventArgs e)
    {
        try
        {
            listener.Start();
            var thread = new Thread(Listen);
            thread.IsBackground = true;
            thread.Start();
            var data = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "BplaPanel");
            Directory.CreateDirectory(data);
            var env = await CoreWebView2Environment.CreateAsync(null, data);
            await view.EnsureCoreWebView2Async(env);
            view.CoreWebView2.Settings.AreDefaultContextMenusEnabled = false;
            view.CoreWebView2.Settings.AreDevToolsEnabled = false;
            view.CoreWebView2.Settings.IsStatusBarEnabled = false;
            view.CoreWebView2.WebMessageReceived += OnWebMessage;
            view.CoreWebView2.NavigationStarting += OnNavigate;
            view.CoreWebView2.NavigationCompleted += delegate { TellChoice(); };
            view.CoreWebView2.Navigate("http://127.0.0.1:" + port + "/");
        }
        catch (Exception ex)
        {
            Log(ex.ToString());
            MessageBox.Show(this, "Не удалось открыть окно панели.\n" + ex.Message, Text, MessageBoxButtons.OK, MessageBoxIcon.Error);
            Close();
        }
    }

    void OnNavigate(object sender, CoreWebView2NavigationStartingEventArgs e)
    {
        if (string.IsNullOrEmpty(e.Uri))
            return;
        if (e.Uri.StartsWith("http://127.0.0.1:" + port + "/", StringComparison.Ordinal))
            return;
        e.Cancel = true;
    }

    void OnWebMessage(object sender, CoreWebView2WebMessageReceivedEventArgs e)
    {
        string raw;
        try { raw = e.TryGetWebMessageAsString(); }
        catch { raw = e.WebMessageAsJson; }
        if (string.IsNullOrEmpty(raw))
            return;
        var cmd = JsonField(raw, "cmd");
        if (cmd == "open")
        {
            var map = JsonField(raw, "map");
            var flight = JsonField(raw, "flight");
            TellScene(true, "Открываю карту…");
            ThreadPool.QueueUserWorkItem(delegate
            {
                string text = OpenScene(map, flight);
                BeginInvoke((Action)delegate { TellScene(false, text); });
            });
        }
    }

    string OpenScene(string map, string flight)
    {
        string title;
        if (!MapTitle(map, out title))
            return "Неизвестная карта.";
        string controller = flight == "manual" ? "mavic_manual" : (flight == "patrol" ? "mavic2pro_controller" : "");
        if (controller.Length == 0)
            return "Выберите патруль или пульт TX12.";
        string who = flight == "manual" ? "пульт TX12" : "патруль";
        string webots = FindWebots();
        if (webots.Length == 0)
            return "Webots R2025a не найден. Установите его и откройте карту снова.";
        string world = Path.Combine(root, "worlds", map);
        string selected = Path.Combine(root, "worlds", "_selected.wbt");
        string script = Path.Combine(root, "_select.ps1");
        if (!File.Exists(world) || !File.Exists(script))
            return "В папке сборки нет карты или сценария подготовки.";
        if (SameChoice(map, flight) && PidsForWorld(selected).Count > 0)
            return title + " уже открыта, управление: " + who + ".";
        var prepare = new ProcessStartInfo();
        prepare.FileName = "powershell.exe";
        prepare.Arguments = "-NoProfile -ExecutionPolicy Bypass -File \"" + script + "\" -World \"" + world + "\" -Controller \"" + controller + "\" -Out \"" + selected + "\" -HideWindow";
        if (flight == "patrol")
            prepare.Arguments += " -Mission \"area\"";
        prepare.UseShellExecute = false;
        prepare.CreateNoWindow = true;
        prepare.RedirectStandardError = true;
        prepare.StandardErrorEncoding = Encoding.UTF8;
        try
        {
            var prep = Process.Start(prepare);
            string error = prep.StandardError.ReadToEnd();
            if (!prep.WaitForExit(30000))
                return "Подготовка карты не завершилась.";
            if (prep.ExitCode != 0)
                return error.Length > 0 ? error.Trim() : "Не удалось подготовить карту.";
        }
        catch (Exception ex)
        {
            Log(ex.ToString());
            return "Не удалось подготовить карту.";
        }
        try
        {
            StopOurWebots(selected);
            var start = new ProcessStartInfo();
            start.FileName = webots;
            start.Arguments = "--mode=realtime --port=1234 \"" + selected + "\"";
            start.UseShellExecute = true;
            Process.Start(start);
            File.WriteAllText(ChoicePath(), map + "\r\n" + flight + "\r\n", new UTF8Encoding(false));
        }
        catch (Exception ex)
        {
            Log(ex.ToString());
            return "Карта подготовлена, но Webots не запустился.";
        }
        return title + " открывается. Панель подключится, когда дрон загрузится. Управление: " + who + ".";
    }

    void StopOurWebots(string worldPath)
    {
        var pids = PidsForWorld(worldPath);
        foreach (int pid in pids)
        {
            try { Process.GetProcessById(pid).Kill(); }
            catch (Exception ex) { Log(ex.Message); }
        }
        for (int i = 0; i < 24 && PidsForWorld(worldPath).Count > 0; i++)
            Thread.Sleep(250);
        Thread.Sleep(1200);
    }

    static List<int> PidsForWorld(string worldPath)
    {
        var matched = new List<int>();
        var searcher = new ManagementObjectSearcher("SELECT ProcessId, ParentProcessId, CommandLine FROM Win32_Process WHERE Name = 'webotsw.exe' OR Name = 'webots-bin.exe'");
        foreach (ManagementObject row in searcher.Get())
        {
            int pid = Convert.ToInt32(row["ProcessId"]);
            string command = row["CommandLine"] as string;
            if (CommandHasWorld(command, worldPath))
                matched.Add(pid);
        }
        var kill = new List<int>(matched);
        foreach (ManagementObject row in searcher.Get())
        {
            int pid = Convert.ToInt32(row["ProcessId"]);
            int parent = row["ParentProcessId"] == null ? 0 : Convert.ToInt32(row["ParentProcessId"]);
            if (matched.Contains(parent) && !kill.Contains(pid))
                kill.Add(pid);
        }
        return kill;
    }

    static bool CommandHasWorld(string command, string worldPath)
    {
        if (string.IsNullOrEmpty(command))
            return false;
        if (command.IndexOf(worldPath, StringComparison.OrdinalIgnoreCase) >= 0)
            return true;
        string slash = worldPath.Replace('\\', '/');
        return command.IndexOf(slash, StringComparison.OrdinalIgnoreCase) >= 0;
    }

    bool SameChoice(string map, string flight)
    {
        string savedMap;
        string savedFlight;
        ReadChoice(out savedMap, out savedFlight);
        return string.Equals(savedMap, map, StringComparison.OrdinalIgnoreCase) && savedFlight == flight;
    }

    void ReadChoice(out string map, out string flight)
    {
        map = "";
        flight = "";
        try
        {
            var lines = File.ReadAllLines(ChoicePath());
            if (lines.Length > 0)
                map = lines[0].Trim();
            if (lines.Length > 1)
                flight = lines[1].Trim();
        }
        catch (IOException)
        {
        }
    }

    string ChoicePath()
    {
        return Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "choice.txt");
    }

    static bool MapTitle(string map, out string title)
    {
        switch (map)
        {
            case "mavic_arena.wbt": title = "Полигон"; return true;
            case "mavic_terrain.wbt": title = "Холмы и лес"; return true;
            case "mavic_city.wbt": title = "Город"; return true;
            case "mavic_shore.wbt": title = "Набережная"; return true;
            case "mavic_river.wbt": title = "Река и мост"; return true;
            case "mavic_village.wbt": title = "Посёлок"; return true;
            case "mavic_port.wbt": title = "Порт"; return true;
            case "mavic_canyon.wbt": title = "Ущелье"; return true;
            case "mavic_fields.wbt": title = "Поля"; return true;
            case "mavic_island.wbt": title = "Остров"; return true;
            default: title = ""; return false;
        }
    }

    void TellChoice()
    {
        string map;
        string flight;
        ReadChoice(out map, out flight);
        Tell("{\"cmd\":\"choice\",\"map\":\"" + JsonEscape(map) + "\",\"flight\":\"" + JsonEscape(flight) + "\"}");
    }

    void TellScene(bool busy, string text)
    {
        Tell("{\"cmd\":\"scene\",\"busy\":" + (busy ? "true" : "false") + ",\"text\":\"" + JsonEscape(text) + "\"}");
    }

    void Tell(string json)
    {
        if (view.CoreWebView2 == null)
            return;
        view.CoreWebView2.PostWebMessageAsJson(json);
    }

    void Listen()
    {
        while (listener.IsListening)
        {
            HttpListenerContext ctx = null;
            try { ctx = listener.GetContext(); }
            catch { break; }
            try { Serve(ctx); }
            catch
            {
                try { ctx.Response.Abort(); }
                catch { }
            }
        }
    }

    void Serve(HttpListenerContext ctx)
    {
        string path = ctx.Request.Url.AbsolutePath;
        if (path != "/" && path != "/mavic_panel.html")
        {
            ctx.Response.StatusCode = 404;
            ctx.Response.Close();
            return;
        }
        byte[] body = File.ReadAllBytes(htmlPath);
        ctx.Response.ContentType = "text/html; charset=utf-8";
        ctx.Response.ContentLength64 = body.Length;
        ctx.Response.OutputStream.Write(body, 0, body.Length);
        ctx.Response.Close();
    }

    void OnClosed(object sender, FormClosedEventArgs e)
    {
        try { listener.Stop(); }
        catch { }
        try { listener.Close(); }
        catch { }
    }

    static string FindWebots()
    {
        var candidates = new List<string>();
        try
        {
            string saved = Path.Combine(Path.GetFullPath(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..")), "webots.path");
            if (File.Exists(saved))
            {
                string line = File.ReadAllText(saved).Trim();
                if (line.Length > 0)
                    candidates.Add(line);
            }
        }
        catch (IOException)
        {
        }
        string home = Environment.GetEnvironmentVariable("WEBOTS_HOME");
        if (!string.IsNullOrEmpty(home))
            candidates.Add(Path.Combine(home, "msys64", "mingw64", "bin", "webotsw.exe"));
        candidates.Add(Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles), "Webots", "msys64", "mingw64", "bin", "webotsw.exe"));
        string programFiles86 = Environment.GetEnvironmentVariable("ProgramFiles(x86)");
        if (!string.IsNullOrEmpty(programFiles86))
            candidates.Add(Path.Combine(programFiles86, "Webots", "msys64", "mingw64", "bin", "webotsw.exe"));
        foreach (string candidate in candidates)
        {
            if (File.Exists(candidate))
                return candidate;
        }
        return "";
    }

    static string JsonField(string json, string name)
    {
        string key = "\"" + name + "\"";
        int at = json.IndexOf(key, StringComparison.Ordinal);
        if (at < 0)
            return "";
        int colon = json.IndexOf(':', at + key.Length);
        if (colon < 0)
            return "";
        int quote = json.IndexOf('"', colon + 1);
        if (quote < 0)
            return "";
        int end = json.IndexOf('"', quote + 1);
        if (end < 0)
            return "";
        return json.Substring(quote + 1, end - quote - 1);
    }

    static string JsonEscape(string text)
    {
        if (text == null)
            return "";
        return text.Replace("\\", "\\\\").Replace("\"", "\\\"").Replace("\r", " ").Replace("\n", " ");
    }

    static void Log(string text)
    {
        try
        {
            File.AppendAllText(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "panel.log"), DateTime.Now.ToString("s") + " " + text + "\r\n", Encoding.UTF8);
        }
        catch { }
    }

    [STAThread]
    static void Main()
    {
        bool created;
        instanceMutex = new Mutex(true, "Local\\BplaPanel", out created);
        if (!created)
        {
            MessageBox.Show("Панель уже открыта.", "Панель БПЛА", MessageBoxButtons.OK, MessageBoxIcon.Information);
            return;
        }
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        int port = 0;
        var listener = new HttpListener();
        for (int candidate = 47321; candidate < 47340; candidate++)
        {
            try
            {
                listener.Prefixes.Add("http://127.0.0.1:" + candidate + "/");
                listener.Start();
                listener.Stop();
                listener.Close();
                port = candidate;
                break;
            }
            catch
            {
                listener.Close();
                listener = new HttpListener();
            }
        }
        if (port == 0)
        {
            MessageBox.Show("Не удалось занять локальный порт для панели.", "Панель БПЛА", MessageBoxButtons.OK, MessageBoxIcon.Error);
            return;
        }
        Application.Run(new PanelForm(port));
        GC.KeepAlive(instanceMutex);
    }

    static Mutex instanceMutex;
}
