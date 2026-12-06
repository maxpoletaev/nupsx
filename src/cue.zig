const std = @import("std");

const log = std.log.scoped(.cue);

pub const Error = error{
    FileIoError,
    InvalidFormat,
    UnknownMode,
    UnknownFileType,
    UnexpectedEof,
};

pub const Diagnostic = struct {
    msg_buf: [256]u8 = undefined,
    msg_len: usize = 0,
    line: usize = 0,

    pub fn msg(self: *const Diagnostic) []const u8 {
        return self.msg_buf[0..self.msg_len];
    }

    pub fn setMessage(self: *Diagnostic, comptime fmt: []const u8, args: anytype) void {
        const result = std.fmt.bufPrint(&self.msg_buf, fmt, args) catch self.msg_buf[0..];
        self.msg_len = result.len;
    }
};

pub const Position = struct {
    minute: u8,
    second: u8,
    frame: u8,

    pub fn toSectors(self: Position) u32 {
        return @as(u32, self.minute) * 60 * 75 +
            @as(u32, self.second) * 75 +
            @as(u32, self.frame);
    }
};

pub const TrackMode = enum {
    mode1_2352,
    mode2_2352,
    mode2_2336,
    audio,
};

pub const FileType = enum {
    binary,
    wave,
    mp3,
    aiff,
};

pub const IndexNode = struct {
    number: u8,
    position: Position,
};

pub const TrackNode = struct {
    number: u8,
    mode: TrackMode,
    pregap: ?Position = null,
    indices: []IndexNode,
};

pub const FileNode = struct {
    filename: []const u8,
    file_type: FileType,
    tracks: []TrackNode,
};

pub const CueSheet = struct {
    files: []FileNode,
};

pub fn parse(allocator: std.mem.Allocator, content: []const u8, diag: ?*Diagnostic) Error!CueSheet {
    var parser = Parser.init(allocator, content, diag);
    defer parser.deinit();

    parser.skipBom();

    while (!parser.eof()) {
        parser.skipWhitespace();
        if (parser.eof()) break;

        const keyword = try parser.parseKeyword();

        switch (keyword) {
            .file => try parser.handleFile(),
            .track => try parser.handleTrack(),
            .index => try parser.handleIndex(),
            .pregap => try parser.handlePregap(),
            .rem, .flags, .postgap => parser.skipLine(),
            else => {},
        }
    }

    return parser.finish();
}

pub fn parseFile(allocator: std.mem.Allocator, io: std.Io, cue_path: []const u8, diag: ?*Diagnostic) Error!CueSheet {
    const file = std.Io.Dir.openFile(.cwd(), io, cue_path, .{}) catch |err| {
        if (diag) |d| d.setMessage("failed to open file: {}", .{err});
        return Error.FileIoError;
    };
    defer file.close(io);

    var buf: [4096]u8 = undefined;
    var reader = file.reader(io, &buf);
    const content = reader.interface.allocRemaining(allocator, .unlimited) catch |err| {
        if (diag) |d| d.setMessage("failed to read file: {}", .{err});
        return Error.FileIoError;
    };
    defer allocator.free(content);

    return parse(allocator, content, diag);
}

pub fn free(allocator: std.mem.Allocator, sheet: *CueSheet) void {
    for (sheet.files) |*file| {
        allocator.free(file.filename);
        for (file.tracks) |*track| {
            allocator.free(track.indices);
        }
        allocator.free(file.tracks);
    }
    allocator.free(sheet.files);
}

const Keyword = enum {
    file,
    track,
    index,
    rem,
    pregap,
    postgap,
    flags,
    unknown,
};

const Parser = struct {
    allocator: std.mem.Allocator,
    content: []const u8,
    pos: usize = 0,
    line: usize = 1,
    diag: ?*Diagnostic,

    files: std.ArrayListUnmanaged(FileNode) = .empty,
    tracks: std.ArrayListUnmanaged(TrackNode) = .empty,
    indices: std.ArrayListUnmanaged(IndexNode) = .empty,

    tmp: struct {
        file_name: ?[]const u8 = null,
        file_type: ?FileType = null,
        track_number: ?u8 = null,
        track_mode: ?TrackMode = null,
        pregap: ?Position = null,
    } = .{},

    fn deinit(self: *@This()) void {
        for (self.files.items) |*file| {
            self.allocator.free(file.filename);
            for (file.tracks) |*track| {
                self.allocator.free(track.indices);
            }
        }

        for (self.tracks.items) |*track| {
            self.allocator.free(track.indices);
        }

        self.indices.deinit(self.allocator);
    }

    fn init(allocator: std.mem.Allocator, content: []const u8, diag: ?*Diagnostic) Parser {
        return .{
            .allocator = allocator,
            .content = content,
            .diag = diag,
        };
    }

    fn eof(self: *const @This()) bool {
        return self.pos >= self.content.len;
    }

    fn peek(self: *const @This()) ?u8 {
        if (self.eof()) return null;
        return self.content[self.pos];
    }

    fn advance(self: *@This()) ?u8 {
        if (self.eof()) return null;
        const c = self.content[self.pos];
        self.pos += 1;
        if (c == '\n') self.line += 1;
        return c;
    }

    fn skipWhitespace(self: *@This()) void {
        while (self.peek()) |c| {
            if (!std.ascii.isWhitespace(c)) break;
            _ = self.advance();
        }
    }

    fn skipBom(self: *@This()) void {
        const bom: [3]u8 = .{ 0xEF, 0xBB, 0xBF };
        for (bom) |b| {
            if (self.peek() == b) {
                _ = self.advance();
            } else {
                break;
            }
        }
    }

    fn skipLine(self: *@This()) void {
        while (self.peek()) |c| {
            _ = self.advance();
            if (c == '\n') break;
        }
    }

    fn setError(self: *const @This(), comptime fmt: []const u8, args: anytype) void {
        if (self.diag) |d| {
            d.line = self.line;
            d.setMessage(fmt, args);
        }
    }

    fn parseWord(self: *@This()) []const u8 {
        const start = self.pos;
        while (self.peek()) |c| {
            if (!std.ascii.isAlphabetic(c) and c != '/' and !std.ascii.isDigit(c)) break;
            _ = self.advance();
        }
        return self.content[start..self.pos];
    }

    fn parseKeyword(self: *@This()) !Keyword {
        const word = self.parseWord();
        if (std.mem.eql(u8, word, "FILE")) return .file;
        if (std.mem.eql(u8, word, "TRACK")) return .track;
        if (std.mem.eql(u8, word, "INDEX")) return .index;
        if (std.mem.eql(u8, word, "REM")) return .rem;
        if (std.mem.eql(u8, word, "PREGAP")) return .pregap;
        if (std.mem.eql(u8, word, "POSTGAP")) return .postgap;
        if (std.mem.eql(u8, word, "FLAGS")) return .flags;

        log.debug("unknown keyword: {s} (line {d})", .{ word, self.line });

        return .unknown;
    }

    fn parseQuotedString(self: *@This()) ![]const u8 {
        self.skipWhitespace();

        if (self.peek() != '"') {
            self.setError("expected opening quote", .{});
            return Error.InvalidFormat;
        }
        _ = self.advance(); // Skip opening quote

        const start = self.pos;
        while (self.peek()) |c| {
            if (c == '"') break;
            _ = self.advance();
        }

        const end = self.pos;
        if (self.peek() != '"') {
            self.setError("expected closing quote", .{});
            return Error.UnexpectedEof;
        }
        _ = self.advance(); // Skip closing quote

        return self.content[start..end];
    }

    fn parseNumber(self: *@This()) Error!u8 {
        self.skipWhitespace();

        var num: u8 = 0;
        var found_digit = false;

        while (self.peek()) |c| {
            if (!std.ascii.isDigit(c)) break;
            found_digit = true;
            num = num * 10 + (c - '0');
            _ = self.advance();
        }

        if (!found_digit) {
            self.setError("expected number", .{});
            return Error.InvalidFormat;
        }
        return num;
    }

    fn parseMode(self: *@This()) Error!TrackMode {
        self.skipWhitespace();

        const mode = self.parseWord();
        if (std.mem.eql(u8, mode, "MODE1/2352")) return .mode1_2352;
        if (std.mem.eql(u8, mode, "MODE2/2352")) return .mode2_2352;
        if (std.mem.eql(u8, mode, "MODE2/2336")) return .mode2_2336;
        if (std.mem.eql(u8, mode, "AUDIO")) return .audio;

        self.setError("unknown track mode: {s}", .{mode});
        return Error.UnknownMode;
    }

    fn parseFileType(self: *@This()) Error!FileType {
        self.skipWhitespace();

        const file_type = self.parseWord();
        if (std.mem.eql(u8, file_type, "BINARY")) return .binary;
        if (std.mem.eql(u8, file_type, "WAVE")) return .wave;
        if (std.mem.eql(u8, file_type, "MP3")) return .mp3;
        if (std.mem.eql(u8, file_type, "AIFF")) return .aiff;

        self.setError("unknown file type: {s}", .{file_type});
        return Error.UnknownFileType;
    }

    fn parsePosition(self: *@This()) Error!Position {
        const minute = try self.parseNumber();

        if (self.peek() != ':') {
            self.setError("expected ':' after minute", .{});
            return Error.InvalidFormat;
        }
        _ = self.advance(); // Skip ':'

        const second = try self.parseNumber();

        if (self.peek() != ':') {
            self.setError("expected ':' after second", .{});
            return Error.InvalidFormat;
        }
        _ = self.advance(); // Skip ':'

        const frame = try self.parseNumber();

        return Position{
            .minute = minute,
            .second = second,
            .frame = frame,
        };
    }

    fn handleFile(self: *@This()) Error!void {
        self.finalizeTrack();
        self.finalizeFile();

        const filename = try self.parseQuotedString();
        const path = self.allocator.dupe(u8, filename) catch @panic("OOM");

        const file_type = try self.parseFileType();

        log.debug("found FILE: {s} type={s}", .{ filename, @tagName(file_type) });

        self.tmp.file_name = path;
        self.tmp.file_type = file_type;

        self.skipLine();
    }

    fn handleTrack(self: *@This()) Error!void {
        if (self.tmp.file_name == null) {
            self.setError("TRACK found before FILE", .{});
            return Error.InvalidFormat;
        }

        self.finalizeTrack();

        const track_num = try self.parseNumber();
        const mode = try self.parseMode();

        log.debug("found TRACK: number={d}, mode={s}", .{ track_num, @tagName(mode) });

        self.tmp.track_number = track_num;
        self.tmp.track_mode = mode;

        self.skipLine();
    }

    fn handleIndex(self: *@This()) Error!void {
        if (self.tmp.file_name == null) {
            self.setError("INDEX found before FILE", .{});
            return Error.InvalidFormat;
        }

        if (self.tmp.track_number == null) {
            self.setError("INDEX found before TRACK", .{});
            return Error.InvalidFormat;
        }

        const index_num = try self.parseNumber();
        const pos = try self.parsePosition();

        log.debug(
            "found INDEX: number={d}, position={d:0>2}:{d:0>2}:{d:0>2}",
            .{ index_num, pos.minute, pos.second, pos.frame },
        );

        const index = IndexNode{
            .number = index_num,
            .position = pos,
        };

        self.indices.append(self.allocator, index) catch @panic("OOM");

        self.skipLine();
    }

    fn handlePregap(self: *@This()) Error!void {
        if (self.tmp.track_number == null) {
            self.setError("PREGAP found before TRACK", .{});
            return Error.InvalidFormat;
        }

        const pos = try self.parsePosition();
        log.debug(
            "found PREGAP: {d:0>2}:{d:0>2}:{d:0>2}",
            .{ pos.minute, pos.second, pos.frame },
        );
        self.tmp.pregap = pos;

        self.skipLine();
    }

    fn finalizeTrack(self: *@This()) void {
        if (self.tmp.track_number) |track_num| {
            const track = TrackNode{
                .number = track_num,
                .mode = self.tmp.track_mode.?,
                .pregap = self.tmp.pregap,
                .indices = self.indices.toOwnedSlice(self.allocator) catch @panic("OOM"),
            };
            self.tracks.append(self.allocator, track) catch @panic("OOM");
            self.tmp.track_number = null;
            self.tmp.track_mode = null;
            self.tmp.pregap = null;
        }
    }

    fn finalizeFile(self: *@This()) void {
        if (self.tmp.file_name) |path| {
            const file = FileNode{
                .filename = path,
                .file_type = self.tmp.file_type.?,
                .tracks = self.tracks.toOwnedSlice(self.allocator) catch @panic("OOM"),
            };
            self.files.append(self.allocator, file) catch @panic("OOM");
            self.tmp.file_name = null;
            self.tmp.file_type = null;
        }
    }

    fn finish(self: *@This()) CueSheet {
        self.finalizeTrack();
        self.finalizeFile();

        return CueSheet{
            .files = self.files.toOwnedSlice(self.allocator) catch @panic("OOM"),
        };
    }
};

test "parseValid" {
    const content =
        \\REM Generated by some tool
        \\FILE "track01.bin" BINARY
        \\  TRACK 01 MODE1/2352
        \\    INDEX 00 00:00:00
        \\    INDEX 01 00:02:00
        \\  TRACK 02 MODE2/2352
        \\    PREGAP 00:02:00
        \\    INDEX 01 05:30:45
        \\FILE "track03.bin" BINARY
        \\  TRACK 03 AUDIO
        \\    FLAGS DCP
        \\    INDEX 00 00:00:00
        \\    INDEX 01 00:02:33
        \\FILE "track04.wav" WAVE
        \\  TRACK 04 AUDIO
        \\    INDEX 01 00:00:00
        \\REM End of cue sheet
    ;

    var sheet = try parse(std.testing.allocator, content, null);
    defer free(std.testing.allocator, &sheet);

    try std.testing.expectEqual(@as(usize, 3), sheet.files.len);

    try std.testing.expectEqualStrings("track01.bin", sheet.files[0].filename);
    try std.testing.expectEqual(FileType.binary, sheet.files[0].file_type);
    try std.testing.expectEqual(@as(usize, 2), sheet.files[0].tracks.len);

    const track1 = sheet.files[0].tracks[0];
    try std.testing.expectEqual(@as(u8, 1), track1.number);
    try std.testing.expectEqual(TrackMode.mode1_2352, track1.mode);
    try std.testing.expectEqual(@as(?Position, null), track1.pregap);
    try std.testing.expectEqual(@as(usize, 2), track1.indices.len);
    try std.testing.expectEqual(@as(u8, 0), track1.indices[0].number);
    try std.testing.expectEqual(@as(u8, 1), track1.indices[1].number);
    try std.testing.expectEqual(@as(u8, 0), track1.indices[1].position.minute);
    try std.testing.expectEqual(@as(u8, 2), track1.indices[1].position.second);
    try std.testing.expectEqual(@as(u8, 0), track1.indices[1].position.frame);

    const track2 = sheet.files[0].tracks[1];
    try std.testing.expectEqual(@as(u8, 2), track2.number);
    try std.testing.expectEqual(TrackMode.mode2_2352, track2.mode);
    try std.testing.expectEqual(@as(?Position, .{ .minute = 0, .second = 2, .frame = 0 }), track2.pregap);
    try std.testing.expectEqual(@as(usize, 1), track2.indices.len);
    try std.testing.expectEqual(@as(u8, 5), track2.indices[0].position.minute);
    try std.testing.expectEqual(@as(u8, 30), track2.indices[0].position.second);
    try std.testing.expectEqual(@as(u8, 45), track2.indices[0].position.frame);

    try std.testing.expectEqualStrings("track03.bin", sheet.files[1].filename);
    try std.testing.expectEqual(FileType.binary, sheet.files[1].file_type);
    try std.testing.expectEqual(@as(usize, 1), sheet.files[1].tracks.len);

    const track3 = sheet.files[1].tracks[0];
    try std.testing.expectEqual(@as(u8, 3), track3.number);
    try std.testing.expectEqual(TrackMode.audio, track3.mode);
    try std.testing.expectEqual(@as(usize, 2), track3.indices.len);

    try std.testing.expectEqualStrings("track04.wav", sheet.files[2].filename);
    try std.testing.expectEqual(FileType.wave, sheet.files[2].file_type);
}

test "parseBadCueSheet" {
    const content =
        \\FILE missing opening quote BINARY
        \\  TRACK 01 MODE2/2352
        \\    INDEX 09 00:00:00
    ;
    var diag: Diagnostic = .{};
    const ret = parse(std.testing.allocator, content, &diag);
    try std.testing.expectError(Error.InvalidFormat, ret);
    try std.testing.expectEqual(@as(usize, 1), diag.line);
    try std.testing.expectEqualStrings("expected opening quote", diag.msg());
}
