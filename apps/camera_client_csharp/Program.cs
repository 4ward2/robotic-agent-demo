// Minimal C# consumer for capture_service.py. Works with .NET 10 and can be
// dropped into Unity (replace Console output with Texture2D uploads).
using System.Buffers.Binary;
using System.Diagnostics;
using System.Net.Sockets;
using System.Text;

const string DefaultHost = "127.0.0.1";
const int DefaultPort = 7777;

string host = args.Length > 0 ? args[0] : DefaultHost;
int port = args.Length > 1 ? int.Parse(args[1]) : DefaultPort;
int targetFrames = args.Length > 2 ? int.Parse(args[2]) : 90;
string? saveDir = args.Length > 3 ? args[3] : null;

using var client = new TcpClient();
client.NoDelay = true;
client.Connect(host, port);
using var stream = client.GetStream();

string meta = ReadLine(stream);
Console.WriteLine("meta: " + (meta.Length > 900 ? meta[..900] + "..." : meta));

var sw = Stopwatch.StartNew();
long bytes = 0;
int frames = 0;
bool saved = false;
var counts = new Dictionary<int, int>();

while (frames < targetFrames)
{
    byte[] header = ReadExact(stream, 28);
    if (header.Length == 0) break;
    if (Encoding.ASCII.GetString(header, 0, 4) != "NRC1")
        throw new InvalidDataException("bad magic");

    ushort version = BinaryPrimitives.ReadUInt16LittleEndian(header.AsSpan(4));
    ushort count = BinaryPrimitives.ReadUInt16LittleEndian(header.AsSpan(6));
    ulong seq = BinaryPrimitives.ReadUInt64LittleEndian(header.AsSpan(8));
    ulong tsNs = BinaryPrimitives.ReadUInt64LittleEndian(header.AsSpan(16));
    uint total = BinaryPrimitives.ReadUInt32LittleEndian(header.AsSpan(24));
    if (version != 1) throw new InvalidDataException($"bad version {version}");

    var descs = new (byte id, byte fmt, ushort flags, ushort w, ushort h, uint size)[count];
    for (int i = 0; i < count; i++)
    {
        byte[] d = ReadExact(stream, 12);
        descs[i] = (d[0], d[1],
            BinaryPrimitives.ReadUInt16LittleEndian(d.AsSpan(2)),
            BinaryPrimitives.ReadUInt16LittleEndian(d.AsSpan(4)),
            BinaryPrimitives.ReadUInt16LittleEndian(d.AsSpan(6)),
            BinaryPrimitives.ReadUInt32LittleEndian(d.AsSpan(8)));
    }

    foreach (var d in descs)
    {
        byte[] payload = ReadExact(stream, (int)d.size);
        bytes += payload.Length;
        counts[d.id] = counts.GetValueOrDefault(d.id) + 1;
        if (!saved && saveDir is not null)
        {
            Directory.CreateDirectory(saveDir);
            string name = d.id switch
            {
                1 => "depth.u16",
                2 => "ir.u16",
                3 => d.fmt == 3 ? "color.jpg" : "color.rgb",
                _ => $"stream{d.id}.bin"
            };
            File.WriteAllBytes(Path.Combine(saveDir, name), payload);
        }
    }
    if (!saved && saveDir is not null)
    {
        Directory.CreateDirectory(saveDir);
        File.WriteAllText(Path.Combine(saveDir, "meta.json"), meta);
        saved = true;
    }
    frames++;
    if (frames % 30 == 0)
    {
        double sec = sw.Elapsed.TotalSeconds;
        Console.WriteLine($"seq={seq} frames={frames} {frames / sec:F1} fps {bytes / sec / 1e6:F1} MB/s " +
                          $"depth={counts.GetValueOrDefault(1)} ir={counts.GetValueOrDefault(2)} color={counts.GetValueOrDefault(3)}");
    }
}

double elapsed = sw.Elapsed.TotalSeconds;
Console.WriteLine($"done: {frames} frames in {elapsed:F2}s -> {frames / elapsed:F1} fps, {bytes / elapsed / 1e6:F1} MB/s");

static string ReadLine(Stream s)
{
    var sb = new StringBuilder();
    while (true)
    {
        int b = s.ReadByte();
        if (b < 0) throw new EndOfStreamException();
        if (b == '\n') break;
        sb.Append((char)b);
    }
    return sb.ToString();
}

static byte[] ReadExact(Stream s, int n)
{
    byte[] buf = new byte[n];
    int off = 0;
    while (off < n)
    {
        int k = s.Read(buf, off, n - off);
        if (k <= 0) return off == 0 ? Array.Empty<byte>() : throw new EndOfStreamException();
        off += k;
    }
    return buf;
}
