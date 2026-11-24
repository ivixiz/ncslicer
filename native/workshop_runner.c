/* Windows x64 process boundary for Photon Workshop 4.1.8 TreeSupportLib.
 * The Linux caller checks the DLL build before starting this executable.
 * The MSVC layouts here are specific to that build. */
typedef unsigned int Word;
typedef unsigned long long Size;
typedef unsigned short Wide;
typedef void *Handle;

#define IMPORT __declspec(dllimport)
IMPORT Handle GetStdHandle(Word);
IMPORT int WriteFile(Handle, const void *, Word, Word *, Handle);
IMPORT int ReadFile(Handle, void *, Word, Word *, Handle);
IMPORT Handle CreateFileW(const Wide *, Word, Word, Handle, Word, Word, Handle);
IMPORT int CloseHandle(Handle);
IMPORT Word GetFileSize(Handle, Word *);
IMPORT Word GetEnvironmentVariableW(const Wide *, Wide *, Word);
IMPORT int SetDllDirectoryW(const Wide *);
IMPORT Handle LoadLibraryW(const Wide *);
IMPORT Handle GetProcAddress(Handle, const char *);
IMPORT void ExitProcess(Word);

int _fltused;

enum { INPUT_MAGIC = 0x314e4957, MAX_INPUT = 512 * 1024 * 1024 };

typedef struct {
    Word magic, mode, vertices, faces, json_size, config_index;
} Request;

typedef struct {
    Word type;
    float matrix[16];
    const void *vertices;
    Word vertex_count;
    const void *faces;
    Word face_count;
} Model;

_Static_assert(sizeof(Model) == 0x68, "Workshop model descriptor");
_Static_assert(__builtin_offsetof(Model, vertices) == 0x48, "Workshop vertex pointer");
_Static_assert(__builtin_offsetof(Model, faces) == 0x58, "Workshop index pointer");

static __declspec(noreturn) void fail(const char *message) {
    Word length = 0, written;
    while (message[length]) length++;
    WriteFile(GetStdHandle((Word)-12), message, length, &written, 0);
    ExitProcess(1);
    __builtin_unreachable();
}

static void write_all(Handle file, const void *data, Word size) {
    Word written;
    if (!WriteFile(file, data, size, &written, 0) || written != size)
        fail("Cannot write Workshop result\n");
}

static void *open_file(const Wide *path, Word mode, Word disposition) {
    Handle file = CreateFileW(path, mode, 1, 0, disposition, 0, 0);
    if (file == (Handle)-1) fail("Cannot open Workshop exchange file\n");
    return file;
}

/* Each mesh has a vector of three floats per vertex, then a vector of three
 * int32 indices per triangle. Unused meshes have empty vectors. */
static void write_mesh(Handle file, const Size *mesh) {
    if (mesh[1] < mesh[0] || mesh[5] < mesh[4]) fail("Invalid Workshop mesh span\n");
    Size vertices = mesh[1] - mesh[0], faces = mesh[5] - mesh[4];
    if (!faces) return;
    if (!vertices || vertices % 12 || faces % 12 || vertices > MAX_INPUT || faces > MAX_INPUT)
        fail("Invalid Workshop mesh size\n");
    Word header[2];
    header[0] = (Word)(vertices / 12);
    header[1] = (Word)(faces / 12);
    write_all(file, header, sizeof header);
    write_all(file, (const void *)mesh[0], (Word)vertices);
    write_all(file, (const void *)mesh[4], (Word)faces);
}

static void write_scene_mesh(const Size *output) {
    Handle file = open_file(L"supports.bin", 0x40000000, 2);
    if ((output[1] - output[0]) % 0x50 || (output[4] - output[3]) % 0x68)
        fail("Invalid Workshop member size\n");
    for (const Size *tree = (const Size *)output[0]; tree != (const Size *)output[1]; tree += 10) {
        if ((tree[3] - tree[2]) % 0x50 || (tree[6] - tree[5]) % 0x48)
            fail("Invalid Workshop tree mesh size\n");
        for (const Size *edge = (const Size *)tree[2]; edge != (const Size *)tree[3]; edge += 10)
            write_mesh(file, edge + 2);
        for (const Size *joint = (const Size *)tree[5]; joint != (const Size *)tree[6]; joint += 9)
            write_mesh(file, joint + 1);
    }
    for (const Size *brace = (const Size *)output[3]; brace != (const Size *)output[4]; brace += 13)
        write_mesh(file, brace + 5);
    CloseHandle(file);
    file = open_file(L"base.bin", 0x40000000, 2);
    write_mesh(file, output + 6);
    CloseHandle(file);
}

static void load_library_name(Wide *path, Word capacity) {
    Word length = GetEnvironmentVariableW(L"ANYCUBIC_WORKSHOP_WINDOWS_DIR", path, capacity);
    if (!length || length + 20 >= capacity || !SetDllDirectoryW(path))
        fail("Cannot set Photon Workshop DLL directory\n");
    const Wide *suffix = L"\\TreeSupportLib.dll";
    do {
        path[length++] = *suffix;
    } while (*suffix++);
}

void start(void) {
    static Wide library_name[32768];
    load_library_name(library_name, 32768);
    char *library = LoadLibraryW(library_name);
    Handle runtime = LoadLibraryW(L"ucrtbase.dll");
    if (!library || !runtime) fail("Cannot load TreeSupportLib or its runtime\n");
    void *(*allocate)(Size) = (void *)GetProcAddress(runtime, "malloc");
    void *(*instance)(void **) = (void *)GetProcAddress(library,
        "?Instance@TreeSupportLibExport@AnycubicSupport@@SA?AV?$shared_ptr@VTreeSupportLibExport@AnycubicSupport@@@std@@XZ");
    if (!allocate || !instance) fail("TreeSupportLib exports unavailable\n");

    Handle file = open_file(L"request.bin", 0x80000000, 3);
    Word high = 0, got;
    Word length = GetFileSize(file, &high);
    if (high || length < sizeof(Request) || length > MAX_INPUT) fail("Invalid Workshop request size\n");
    Request *request = allocate(length);
    if (!request || !ReadFile(file, request, length, &got, 0) || got != length)
        fail("Cannot read Workshop request\n");
    CloseHandle(file);
    Size mesh_bytes = ((Size)request->vertices + request->faces) * 12;
    if (request->magic != INPUT_MAGIC || request->mode > 1 || !request->vertices || !request->faces ||
        request->json_size < 16 || sizeof(Request) + mesh_bytes + request->json_size != length)
        fail("Invalid Workshop request layout\n");
    const char *data = (const char *)(request + 1);
    const char *json_data = data + mesh_bytes;

    static void *owner[2];
    instance(owner);
    char *engine = owner[0];
    if (!engine) fail("Cannot create Workshop support engine\n");
    void **methods = *(void ***)engine;
    /* FUN_1800cb390 consumes an MSVC std::string by value. Its destructor
     * reads the original malloc address before an aligned large buffer. */
    Size json_size = request->json_size;
    char *allocation = allocate(json_size + 48);
    if (!allocation) fail("Cannot allocate Workshop JSON\n");
    char *parsed_text = allocation;
    if (json_size + 1 >= 0x1000) {
        parsed_text = (char *)(((Size)allocation + 39) & ~31ULL);
        ((char **)parsed_text)[-1] = allocation;
    }
    for (Size i = 0; i < json_size; i++) parsed_text[i] = json_data[i];
    parsed_text[json_size] = 0;
    Size input_string[4];
    input_string[0] = (Size)parsed_text;
    input_string[1] = 0;
    input_string[2] = input_string[3] = json_size;
    void (*init_graph)(Size *) = (void *)(library + 0x645d0);
    unsigned char (*decode_graph)(void *, Size *, Size *) = (void *)(library + 0xcb390);
    static Size source_graph[24];
    init_graph(source_graph);
    Size offset = (Size)request->config_index * 0x174;
    if (!decode_graph(engine, input_string, source_graph) || source_graph[9] < source_graph[8] ||
        source_graph[9] - source_graph[8] < offset + 0x174)
        fail("Cannot decode Workshop support configuration\n");
    unsigned char (*set_config)(void *, const void *) = methods[0x218 / 8];
    if (!set_config(engine, (const void *)(source_graph[8] + offset)))
        fail("Cannot set Workshop support configuration\n");

    static Model model;
    model.matrix[0] = model.matrix[5] = model.matrix[10] = model.matrix[15] = 1.0f;
    model.vertices = data;
    model.vertex_count = request->vertices;
    model.faces = data + (Size)request->vertices * 12;
    model.face_count = request->faces;
    const Model *models[3];
    models[0] = &model;
    models[1] = models[2] = &model + 1;
    if (request->mode == 1) {
        unsigned char (*set_model)(void *, const Model **, int, Size) = methods[0x200 / 8];
        unsigned char (*restore)(void *, Size *) = methods[0x1b8 / 8];
        if (!set_model(engine, models, 0, 0)) fail("Cannot initialize Workshop model\n");
        /* A borrowed std::string view. Restore makes its own aligned copy. */
        Size archived[4];
        archived[0] = (Size)json_data;
        archived[1] = 0;
        archived[2] = archived[3] = json_size;
        if (!restore(engine, archived)) fail("Cannot restore Workshop graph\n");
    } else {
        static Size generated[32];
        unsigned char (*generate)(void *, const Model **, Size *) = methods[0x150 / 8];
        if (!generate(engine, models, generated)) fail("Workshop generation failed\n");
    }

    /* The original serializer binds this context to the engine's model and
     * current trees. Request its mesh-emitting variant with the same context. */
    static Size graph_text[4] = {0, 0, 0, 15};
    static Size resulting_graph[24], buffers[32], analytic[32], unused[64];
    void (*get_graph)(void *, Size *, Size *) = methods[0x1d8 / 8];
    get_graph(engine, graph_text, unused);
    if (graph_text[3] < 16 || !graph_text[2] || graph_text[2] > MAX_INPUT)
        fail("Workshop returned no graph\n");
    file = open_file(L"result.json", 0x40000000, 2);
    write_all(file, (const void *)graph_text[0], (Word)graph_text[2]);
    CloseHandle(file);
    init_graph(resulting_graph);
    void (*get_mesh)(void *, Size *, Size *, Size *, Size *, int) = (void *)(library + 0xc7f50);
    get_mesh(engine + 0x258, graph_text, buffers, analytic, resulting_graph, 1);
    write_scene_mesh(buffers);
    ExitProcess(0);
}
