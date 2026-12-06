using System;
using System.Diagnostics;
using System.IO;
using System.IO.Compression;
using System.Reflection;
using System.Text;
using System.Threading;
using System.Windows.Forms;

internal static class SetupProgram
{
    [STAThread]
    static void Main()
    {
        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        string[] args = Environment.GetCommandLineArgs();
        if (args.Length >= 4 && args[1] == "/quiet")
        {
            string error;
            bool ok = Installer.Install(args[2], args[3], false, false, null, out error);
            if (!ok)
            {
                try
                {
                    File.WriteAllText(Path.Combine(Path.GetTempPath(), "bpla-setup-error.txt"), error ?? "", Encoding.UTF8);
                }
                catch (IOException)
                {
                }
                Environment.Exit(1);
            }
            return;
        }
        Application.Run(new SetupForm());
    }
}

internal sealed class SetupForm : Form
{
    readonly TextBox destBox;
    readonly TextBox webotsBox;
    readonly CheckBox shortcutBox;
    readonly CheckBox launchBox;
    readonly Label status;
    readonly Button installButton;
    readonly Button cancelButton;
    bool busy;

    internal SetupForm()
    {
        Text = "Установка БПЛА сборки";
        FormBorderStyle = FormBorderStyle.FixedDialog;
        MaximizeBox = false;
        MinimizeBox = false;
        StartPosition = FormStartPosition.CenterScreen;
        ClientSize = new System.Drawing.Size(640, 300);
        Font = new System.Drawing.Font("Segoe UI", 10f);

        var destLabel = new Label();
        destLabel.Text = "Папка сборки";
        destLabel.SetBounds(16, 16, 400, 22);
        destBox = new TextBox();
        destBox.Text = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments), "БПЛА сборка");
        destBox.SetBounds(16, 40, 490, 26);
        var destBrowse = new Button();
        destBrowse.Text = "Обзор";
        destBrowse.SetBounds(516, 38, 108, 28);
        destBrowse.Click += delegate { Browse(destBox, "Куда установить сборку"); };

        var webotsLabel = new Label();
        webotsLabel.Text = "Папка Webots";
        webotsLabel.SetBounds(16, 78, 400, 22);
        webotsBox = new TextBox();
        webotsBox.Text = Installer.SuggestWebotsFolder();
        webotsBox.SetBounds(16, 102, 490, 26);
        var webotsBrowse = new Button();
        webotsBrowse.Text = "Обзор";
        webotsBrowse.SetBounds(516, 100, 108, 28);
        webotsBrowse.Click += delegate { Browse(webotsBox, "Где установлен Webots R2025a"); };

        var hint = new Label();
        hint.Text = "В папке Webots должен быть файл msys64\\mingw64\\bin\\webotsw.exe. Без него установка не продолжится.";
        hint.SetBounds(16, 136, 608, 40);

        shortcutBox = new CheckBox();
        shortcutBox.Text = "Ярлык на рабочем столе";
        shortcutBox.Checked = true;
        shortcutBox.SetBounds(16, 180, 280, 24);
        launchBox = new CheckBox();
        launchBox.Text = "Открыть панель после установки";
        launchBox.Checked = true;
        launchBox.SetBounds(300, 180, 320, 24);

        status = new Label();
        status.Text = "Выберите папки и нажмите «Установить».";
        status.SetBounds(16, 214, 608, 36);

        installButton = new Button();
        installButton.Text = "Установить";
        installButton.SetBounds(400, 256, 110, 30);
        installButton.Click += OnInstall;
        cancelButton = new Button();
        cancelButton.Text = "Отмена";
        cancelButton.SetBounds(516, 256, 108, 30);
        cancelButton.Click += delegate { Close(); };

        Controls.Add(destLabel);
        Controls.Add(destBox);
        Controls.Add(destBrowse);
        Controls.Add(webotsLabel);
        Controls.Add(webotsBox);
        Controls.Add(webotsBrowse);
        Controls.Add(hint);
        Controls.Add(shortcutBox);
        Controls.Add(launchBox);
        Controls.Add(status);
        Controls.Add(installButton);
        Controls.Add(cancelButton);
        AcceptButton = installButton;
        CancelButton = cancelButton;
        FormClosing += OnClosing;
    }

    void Browse(TextBox box, string description)
    {
        using (var dialog = new FolderBrowserDialog())
        {
            dialog.Description = description;
            if (Directory.Exists(box.Text))
                dialog.SelectedPath = box.Text;
            if (dialog.ShowDialog(this) == DialogResult.OK)
                box.Text = dialog.SelectedPath;
        }
    }

    void OnInstall(object sender, EventArgs e)
    {
        string dest = destBox.Text.Trim();
        string webots = webotsBox.Text.Trim();
        if (dest.Length == 0)
        {
            MessageBox.Show(this, "Укажите папку сборки.", Text, MessageBoxButtons.OK, MessageBoxIcon.Information);
            return;
        }
        if (Installer.ResolveWebots(webots) == null)
        {
            MessageBox.Show(this, "В выбранной папке нет Webots R2025a.\r\nНужен файл msys64\\mingw64\\bin\\webotsw.exe.", Text, MessageBoxButtons.OK, MessageBoxIcon.Warning);
            return;
        }
        if (File.Exists(Path.Combine(dest, "Запуск.bat")))
        {
            var answer = MessageBox.Show(this, "В этой папке уже есть сборка. Заменить её файлы?", Text, MessageBoxButtons.YesNo, MessageBoxIcon.Question);
            if (answer != DialogResult.Yes)
                return;
        }
        busy = true;
        installButton.Enabled = false;
        bool shortcut = shortcutBox.Checked;
        bool launch = launchBox.Checked;
        ThreadPool.QueueUserWorkItem(delegate
        {
            string error;
            bool ok = Installer.Install(dest, webots, shortcut, launch, delegate(string message)
            {
                BeginInvoke((Action)delegate { status.Text = message; });
            }, out error);
            BeginInvoke((Action)delegate { Finish(ok, error); });
        });
    }

    void Finish(bool ok, string error)
    {
        busy = false;
        installButton.Enabled = true;
        if (!ok)
        {
            status.Text = error ?? "Установка не выполнена.";
            MessageBox.Show(this, status.Text, Text, MessageBoxButtons.OK, MessageBoxIcon.Error);
            return;
        }
        status.Text = "Сборка установлена.";
        MessageBox.Show(this, "Сборка установлена. Webots для неё записан.", Text, MessageBoxButtons.OK, MessageBoxIcon.Information);
        Close();
    }

    void OnClosing(object sender, FormClosingEventArgs e)
    {
        if (busy)
            e.Cancel = true;
    }
}

internal static class Installer
{
    public static string SuggestWebotsFolder()
    {
        string[] roots = new string[]
        {
            Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles), "Webots"),
            Path.Combine(Environment.GetEnvironmentVariable("ProgramFiles(x86)") ?? "", "Webots")
        };
        foreach (string root in roots)
        {
            if (ResolveWebots(root) != null)
                return root;
        }
        string home = Environment.GetEnvironmentVariable("WEBOTS_HOME");
        if (!string.IsNullOrEmpty(home) && ResolveWebots(home) != null)
            return home;
        return "";
    }

    public static string ResolveWebots(string folder)
    {
        if (string.IsNullOrEmpty(folder))
            return null;
        string direct = Path.Combine(folder, "msys64", "mingw64", "bin", "webotsw.exe");
        if (File.Exists(direct))
            return direct;
        string fromMsys = Path.Combine(folder, "mingw64", "bin", "webotsw.exe");
        if (File.Exists(fromMsys))
            return fromMsys;
        string exe = Path.Combine(folder, "webotsw.exe");
        if (File.Exists(exe))
            return exe;
        return null;
    }

    public static bool Install(string dest, string webotsFolder, bool shortcut, bool launch, Action<string> progress, out string error)
    {
        error = "";
        string webotsExe = ResolveWebots(webotsFolder);
        if (webotsExe == null)
        {
            error = "В выбранной папке нет Webots R2025a.";
            return false;
        }
        try
        {
            Directory.CreateDirectory(dest);
        }
        catch (Exception ex)
        {
            error = "Не удалось создать папку сборки. " + ex.Message;
            return false;
        }
        ZipArchive archive = null;
        Stream payload = null;
        try
        {
            long offset;
            long length;
            if (!Payload.Locate(out offset, out length))
            {
                error = "Файл установщика повреждён.";
                return false;
            }
            payload = Payload.Open(offset, length);
            archive = new ZipArchive(payload, ZipArchiveMode.Read);
            int total = archive.Entries.Count;
            int done = 0;
            foreach (ZipArchiveEntry entry in archive.Entries)
            {
                done++;
                string relative = EntryPath(entry.FullName);
                if (relative.Length == 0)
                    continue;
                if (relative.IndexOf("..", StringComparison.Ordinal) >= 0)
                    continue;
                string target = Path.Combine(dest, relative.Replace('/', Path.DirectorySeparatorChar));
                if (entry.FullName.EndsWith("/") || entry.FullName.EndsWith("\\") || relative.EndsWith("/"))
                {
                    Directory.CreateDirectory(target);
                    continue;
                }
                Directory.CreateDirectory(Path.GetDirectoryName(target));
                using (Stream input = entry.Open())
                using (FileStream output = new FileStream(target, FileMode.Create, FileAccess.Write, FileShare.None))
                {
                    input.CopyTo(output);
                }
                if (progress != null && (done % 40 == 0 || done == total))
                    progress("Копирование " + done + " из " + total);
            }
        }
        catch (Exception ex)
        {
            error = "Не удалось скопировать сборку. " + ex.Message;
            return false;
        }
        finally
        {
            if (archive != null)
                archive.Dispose();
            if (payload != null)
                payload.Dispose();
        }
        try
        {
            File.WriteAllText(Path.Combine(dest, "webots.path"), webotsExe + "\r\n", new UTF8Encoding(false));
            WriteUninstall(dest);
            if (shortcut)
                CreateShortcut(dest);
            if (progress != null)
                progress("Сборка установлена.");
            if (launch)
            {
                var start = new ProcessStartInfo();
                start.FileName = Path.Combine(dest, "Запуск.bat");
                start.WorkingDirectory = dest;
                start.UseShellExecute = true;
                Process.Start(start);
            }
        }
        catch (Exception ex)
        {
            error = "Файлы скопированы, но связь с Webots не записана. " + ex.Message;
            return false;
        }
        return true;
    }

    static string EntryPath(string name)
    {
        string text = (name ?? "").Replace('\\', '/').TrimStart('/');
        const string root = "БПЛА сборка/";
        if (text.StartsWith(root, StringComparison.Ordinal))
            text = text.Substring(root.Length);
        return text;
    }

    static void WriteUninstall(string dest)
    {
        string bat = "@echo off\r\nchcp 65001 >nul\r\necho Будут удалены эта папка сборки и ярлык на рабочем столе.\r\npause\r\ndel \"%USERPROFILE%\\Desktop\\БПЛА сборка.lnk\"\r\ncd /d \"%TEMP%\"\r\nstart \"\" /min cmd /c \"timeout /t 2 /nobreak >nul & rmdir /s /q \\\"" + dest + "\\\"\"\r\n";
        File.WriteAllText(Path.Combine(dest, "Удалить.bat"), bat, new UTF8Encoding(true));
    }

    static void CreateShortcut(string dest)
    {
        string desktop = Environment.GetFolderPath(Environment.SpecialFolder.Desktop);
        string linkPath = Path.Combine(desktop, "БПЛА сборка.lnk");
        Type shellType = Type.GetTypeFromProgID("WScript.Shell");
        object shell = Activator.CreateInstance(shellType);
        object link = shellType.InvokeMember("CreateShortcut", BindingFlags.InvokeMethod, null, shell, new object[] { linkPath });
        Type linkType = link.GetType();
        linkType.InvokeMember("TargetPath", BindingFlags.SetProperty, null, link, new object[] { Path.Combine(dest, "Запуск.bat") });
        linkType.InvokeMember("WorkingDirectory", BindingFlags.SetProperty, null, link, new object[] { dest });
        linkType.InvokeMember("Description", BindingFlags.SetProperty, null, link, new object[] { "БПЛА сборка" });
        linkType.InvokeMember("Save", BindingFlags.InvokeMethod, null, link, null);
    }
}

internal static class Payload
{
    public static bool Locate(out long offset, out long length)
    {
        offset = 0;
        length = 0;
        using (var stream = new FileStream(Application.ExecutablePath, FileMode.Open, FileAccess.Read, FileShare.ReadWrite))
        {
            if (stream.Length < 16)
                return false;
            stream.Seek(-16, SeekOrigin.End);
            var tail = new byte[16];
            if (stream.Read(tail, 0, 16) != 16)
                return false;
            string magic = Encoding.ASCII.GetString(tail, 8, 8);
            if (magic != "BPLAINST")
                return false;
            offset = BitConverter.ToInt64(tail, 0);
            length = stream.Length - 16 - offset;
            return offset >= 0 && length > 0;
        }
    }

    public static Stream Open(long offset, long length)
    {
        var stream = new FileStream(Application.ExecutablePath, FileMode.Open, FileAccess.Read, FileShare.ReadWrite);
        return new RangeStream(stream, offset, length);
    }
}

internal sealed class RangeStream : Stream
{
    readonly Stream source;
    readonly long start;
    readonly long length;
    long position;

    public RangeStream(Stream source, long start, long length)
    {
        this.source = source;
        this.start = start;
        this.length = length;
    }

    public override bool CanRead { get { return true; } }
    public override bool CanSeek { get { return true; } }
    public override bool CanWrite { get { return false; } }
    public override long Length { get { return length; } }
    public override long Position
    {
        get { return position; }
        set { position = value; }
    }

    public override void Flush()
    {
    }

    public override int Read(byte[] buffer, int offset, int count)
    {
        if (position >= length)
            return 0;
        if (count > length - position)
            count = (int)(length - position);
        source.Position = start + position;
        int read = source.Read(buffer, offset, count);
        position += read;
        return read;
    }

    public override long Seek(long offset, SeekOrigin origin)
    {
        long next = origin == SeekOrigin.Begin ? offset : (origin == SeekOrigin.Current ? position + offset : length + offset);
        if (next < 0 || next > length)
            throw new IOException("Смещение вне архива установщика.");
        position = next;
        return position;
    }

    public override void SetLength(long value)
    {
        throw new NotSupportedException();
    }

    public override void Write(byte[] buffer, int offset, int count)
    {
        throw new NotSupportedException();
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing)
            source.Dispose();
        base.Dispose(disposing);
    }
}
