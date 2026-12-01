#include <jni.h>
#include <dlfcn.h>
#include <android/log.h>
#include <thread>
#include <mutex>
#include <vector>
#include <chrono>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <sys/mman.h>
#include <unistd.h>
#include "dobby.h"

#define LOG(...) __android_log_print(ANDROID_LOG_INFO, "stndsoft", __VA_ARGS__)

typedef void* Il2CppDomain; typedef void* Il2CppImage; typedef void* Il2CppClass;
typedef void* MethodInfo;   typedef void* FieldInfo;  typedef void* Il2CppAssembly;

struct Api {
    Il2CppDomain (*domain_get)();
    const Il2CppAssembly** (*domain_get_assemblies)(Il2CppDomain, size_t*);
    Il2CppImage* (*assembly_get_image)(const Il2CppAssembly*);
    MethodInfo* (*class_get_method_from_name)(Il2CppClass*, const char*, int);
    FieldInfo* (*class_get_field_from_name)(Il2CppClass*, const char*);
    size_t (*field_get_offset)(FieldInfo*);
    void (*field_static_get_value)(FieldInfo*, void*);
    Il2CppClass* (*class_get_parent)(Il2CppClass*);
    void* (*thread_attach)(Il2CppDomain);
    const char* (*class_get_name)(Il2CppClass*);
    size_t (*image_get_class_count)(Il2CppImage*);
    Il2CppClass* (*image_get_class)(Il2CppImage*, size_t);
    void* (*method_get_pointer)(MethodInfo*);
} A{};

static Il2CppDomain g_domain;

static bool LoadIl2Cpp() {
    void* h = dlopen("libil2cpp.so", RTLD_NOW);
    if (!h) { LOG("no libil2cpp"); return false; }
#define S(f, n) A.f = (decltype(A.f))dlsym(h, n); if (!A.f) { LOG("missing %s", n); return false; }
    S(domain_get, "il2cpp_domain_get")
    S(domain_get_assemblies, "il2cpp_domain_get_assemblies")
    S(assembly_get_image, "il2cpp_assembly_get_image")
    S(class_get_method_from_name, "il2cpp_class_get_method_from_name")
    S(class_get_field_from_name, "il2cpp_class_get_field_from_name")
    S(field_get_offset, "il2cpp_field_get_offset")
    S(field_static_get_value, "il2cpp_field_static_get_value")
    S(class_get_parent, "il2cpp_class_get_parent")
    S(thread_attach, "il2cpp_thread_attach")
    S(class_get_name, "il2cpp_class_get_name")
    S(image_get_class_count, "il2cpp_image_get_class_count")
    S(image_get_class, "il2cpp_image_get_class")
#undef S
    A.method_get_pointer = (decltype(A.method_get_pointer))dlsym(h, "il2cpp_method_get_pointer");
    g_domain = A.domain_get();
    A.thread_attach(g_domain);
    LOG("attached");
    return true;
}

static Il2CppClass* FindClass(const char* name) {
    size_t n = 0;
    const Il2CppAssembly** asms = A.domain_get_assemblies(g_domain, &n);
    for (size_t i = 0; i < n; i++) {
        Il2CppImage* img = A.assembly_get_image(asms[i]);
        if (!img) continue;
        size_t cnt = A.image_get_class_count(img);
        for (size_t c = 0; c < cnt; c++) {
            Il2CppClass* k = A.image_get_class(img, c);
            if (k && A.class_get_name(k) && !strcmp(A.class_get_name(k), name)) return k;
        }
    }
    return nullptr;
}

static void* FindMethod(Il2CppClass* k, const char* n, int argc) {
    if (!k) return nullptr;
    MethodInfo* m = A.class_get_method_from_name(k, n, argc);
    if (!m) return nullptr;
    return A.method_get_pointer ? A.method_get_pointer(m) : *(void**)m;
}

static int FindOffset(Il2CppClass* k, std::initializer_list<const char*> names) {
    for (Il2CppClass* c = k; c; c = A.class_get_parent(c))
        for (const char* n : names) {
            FieldInfo* f = A.class_get_field_from_name(c, n);
            if (f) return (int)A.field_get_offset(f);
        }
    return 0;
}

static FieldInfo* FindStatic(Il2CppClass* k, std::initializer_list<const char*> names) {
    for (Il2CppClass* c = k; c; c = A.class_get_parent(c))
        for (const char* n : names) {
            FieldInfo* f = A.class_get_field_from_name(c, n);
            if (f) return f;
        }
    return nullptr;
}

struct Vec3 { float x, y, z; };
struct Vec2 { float x, y; };
struct Mat4 { float m[16]; };

static Mat4 Mul(const Mat4& a, const Mat4& b) {
    Mat4 r{};
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) {
        float s = 0;
        for (int k = 0; k < 4; k++) s += a.m[i * 4 + k] * b.m[k * 4 + j];
        r.m[i * 4 + j] = s;
    }
    return r;
}

static bool W2S(const Vec3& w, const Mat4& vp, float sw, float sh, Vec2& o) {
    float x  = vp.m[0] * w.x + vp.m[1] * w.y + vp.m[2] * w.z + vp.m[3];
    float y  = vp.m[4] * w.x + vp.m[5] * w.y + vp.m[6] * w.z + vp.m[7];
    float cw = vp.m[12] * w.x + vp.m[13] * w.y + vp.m[14] * w.z + vp.m[15];
    if (cw < 0.001f) return false;
    o.x = (x / cw + 1.f) * 0.5f * sw;
    o.y = (1.f - y / cw) * 0.5f * sh;
    return true;
}

enum { F_BOX = 1, F_SKEL = 2, F_HP = 4, F_DIST = 8, F_RADAR = 16, F_TEST = 32 };

static std::mutex g_mtx;
static std::vector<float> g_boxes, g_skel, g_radar;
static int g_flags = F_BOX;
static float g_sw, g_sh;
static bool g_ready;
static char g_status[320] = "start";

struct Ent { void* self; int stamp; Vec3 smooth; bool smoothOk; };
static std::vector<Ent> g_ents;
static int g_frame;

static Il2CppClass *KPlayer, *KCam, *KTransform, *KModel;
static void *M_pos, *M_tr, *M_posTr, *M_camMain, *M_w2c, *M_proj;
static FieldInfo *F_local = nullptr, *F_all = nullptr;
static int off_hp, off_model, off_bones;
static float EYE = 1.72f;

static inline bool Ok(void* p) {
    if (!p || (uintptr_t)p < 0x1000000 || (uintptr_t)p > 0x7F0000000000) return false;
    return msync((void*)((uintptr_t)p & ~0xFFFULL), 0x1000, MS_ASYNC) == 0;
}
template <class T> static inline T Rd(void* b, int o) { return *(T*)((uint8_t*)b + o); }

static Vec3 PosOf(void* pl) {
    if (M_pos) return ((Vec3(*)(void*))M_pos)(pl);
    void* tr = ((void*(*)(void*))M_tr)(pl);
    if (!Ok(tr)) return {0, 0, 0};
    return ((Vec3(*)(void*))M_posTr)(tr);
}

static bool Resolve() {
    KPlayer    = FindClass("Player");
    KCam       = FindClass("Camera");
    KTransform = FindClass("Transform");
    KModel     = FindClass("PlayerModel"); if (!KModel) KModel = FindClass("CharacterModel");

    M_pos     = FindMethod(KPlayer, "get_position", 0);
    M_tr      = FindMethod(KPlayer, "get_transform", 0);
    M_posTr   = FindMethod(KTransform, "get_position", 0);
    M_camMain = FindMethod(KCam, "get_main", 0);
    M_w2c     = FindMethod(KCam, "get_worldToCameraMatrix", 0);
    M_proj    = FindMethod(KCam, "get_projectionMatrix", 0);

    F_local   = FindStatic(KPlayer, {"localPlayer", "local", "_local", "myPlayer"});
    off_hp    = FindOffset(KPlayer, {"hp", "health", "_hp", "Health"});
    off_model = FindOffset(KPlayer, {"model", "_model", "playerModel"});
    off_bones = KModel ? FindOffset(KModel, {"bones", "_bones"}) : 0;

    if (!F_all) {
        const char* owners[] = {"GameManager", "Match", "PlayerManager", "World", "Game"};
        for (const char* o : owners) {
            Il2CppClass* k = FindClass(o);
            if (!k) continue;
            F_all = FindStatic(k, {"allPlayers", "players", "_players", "Players"});
            if (F_all) { LOG("list on %s", o); break; }
        }
    }

    char t[192];
    snprintf(t, sizeof t, " | P:%d C:%d T:%d M:%d hp:%d lc:%d bn:%d ls:%d",
             !!KPlayer, !!KCam, !!KTransform, !!KModel, off_hp, !!F_local, off_bones, !!F_all);
    strncat(g_status, t, sizeof(g_status) - strlen(g_status) - 1);
    LOG("resolve%s", t);

    bool posOk = M_pos || (M_tr && M_posTr);
    return KPlayer && KCam && posOk && M_camMain && M_w2c && M_proj;
}

static void (*orig)(void*, void*);
static void hookUpd(void* self, void* m) {
    orig(self, m);
    if (!Ok(self)) return;
    for (auto& e : g_ents) if (e.self == self) { e.stamp = g_frame; return; }
    if (g_ents.size() < 128) g_ents.push_back({self, g_frame, {}, false});
}

static void Collect() {
    if (!g_ready) return;
    g_frame++;

    void* cam = ((void*(*)())M_camMain)();
    if (!Ok(cam)) return;

    Mat4 w2c{}, proj{};
    ((void(*)(Mat4*, void*))M_w2c)(&w2c, cam);
    ((void(*)(Mat4*, void*))M_proj)(&proj, cam);
    Mat4 vp = Mul(proj, w2c);

    void* camTr = ((void*(*)(void*))M_tr)(cam);
    Vec3 cp = ((Vec3(*)(void*))M_posTr)(camTr);

    void* local = nullptr;
    if (F_local) A.field_static_get_value(F_local, &local);

    std::vector<void*> list;
    if (F_all) {
        void* l = nullptr;
        A.field_static_get_value(F_all, &l);
        if (Ok(l)) {
            void* items = Rd<void*>(l, 0x10);
            int size = Rd<int>(l, 0x18);
            if (Ok(items) && size > 0 && size < 128)
                for (int i = 0; i < size; i++) {
                    void* p = Rd<void*>(items, i * 8);
                    if (Ok(p)) list.push_back(p);
                }
        }
    }
    if (list.empty())
        for (auto& e : g_ents)
            if (g_frame - e.stamp <= 90) list.push_back(e.self);

    std::vector<float> boxes, skel, radar;
    const float sw = g_sw, sh = g_sh;

    for (void* p : list) {
        if (p == local) continue;

        int hp = off_hp ? Rd<int>(p, off_hp) : 100;
        if (hp <= 0 || hp > 1000) continue;

        Vec3 feet = PosOf(p);
        float dx = feet.x - cp.x, dy = feet.y - cp.y, dz = feet.z - cp.z;
        float dist = sqrtf(dx * dx + dy * dy + dz * dz);
        if (dist < 0.4f || dist > 200.f) continue;

        Ent* rec = nullptr;
        for (auto& e : g_ents) if (e.self == p) { rec = &e; break; }
        Vec3 sm = feet;
        if (rec) {
            if (!rec->smoothOk) { rec->smooth = feet; rec->smoothOk = true; }
            else {
                rec->smooth.x += (feet.x - rec->smooth.x) * 0.35f;
                rec->smooth.y += (feet.y - rec->smooth.y) * 0.35f;
                rec->smooth.z += (feet.z - rec->smooth.z) * 0.35f;
            }
            sm = rec->smooth;
        }

        Vec3 head{sm.x, sm.y + EYE + 0.08f, sm.z};
        Vec2 f2, h2;
        if (!W2S(sm, vp, sw, sh, f2) || !W2S(head, vp, sw, sh, h2)) continue;

        float hgt = f2.y - h2.y;
        if (hgt < 4.f || hgt > 2000.f) continue;
        float half = hgt * 0.32f;

        if (g_flags & F_BOX)
            boxes.insert(boxes.end(), {h2.x - half, h2.y, h2.x + half, f2.y, (float)hp, dist});

        if ((g_flags & F_SKEL) && KModel && off_bones && off_model) {
            void* model = Rd<void*>(p, off_model);
            if (Ok(model)) {
                void* arr = Rd<void*>(model, off_bones);
                if (Ok(arr)) {
                    int cnt = Rd<int>(arr, 0x18);
                    void* items = Rd<void*>(arr, 0x20);
                    if (cnt > 20 && cnt < 200 && Ok(items)) {
                        static const int pr[][2] = {
                            {6,5},{5,4},{4,1},{5,9},{9,10},{10,11},
                            {5,12},{12,13},{13,14},{1,15},{15,16},{16,17},{1,18},{18,19},{19,20}
                        };
                        for (auto& q : pr) {
                            void* b1 = Rd<void*>(items, q[0] * 8);
                            void* b2 = Rd<void*>(items, q[1] * 8);
                            if (!Ok(b1) || !Ok(b2)) continue;
                            Vec2 s1, s2;
                            if (!W2S(((Vec3(*)(void*))M_posTr)(b1), vp, sw, sh, s1)) continue;
                            if (!W2S(((Vec3(*)(void*))M_posTr)(b2), vp, sw, sh, s2)) continue;
                            skel.insert(skel.end(), {s1.x, s1.y, s2.x, s2.y});
                        }
                    }
                }
            }
        }

        if (g_flags & F_RADAR) radar.insert(radar.end(), {dx, dz});
    }

    g_ents.erase(std::remove_if(g_ents.begin(), g_ents.end(),
        [](const Ent& e) { return g_frame - e.stamp > 120; }), g_ents.end());

    std::lock_guard<std::mutex> lk(g_mtx);
    g_boxes.swap(boxes); g_skel.swap(skel); g_radar.swap(radar);
}

static void Worker() {
    snprintf(g_status, sizeof g_status, "BUILD %s %s", __DATE__, __TIME__);
    LOG("%s", g_status);

    if (!LoadIl2Cpp()) { strncat(g_status, " | no il2cpp", 20); return; }

    bool ok = false;
    for (int i = 0; i < 60; i++) {
        if (Resolve()) { ok = true; break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }
    if (!ok) { strncat(g_status, " | NOT FOUND", 20); return; }

    void* up = FindMethod(KPlayer, "Update", 0);
    if (up) DobbyHook(up, (void*)hookUpd, (void**)&orig);
    if (!up && !F_all) { strncat(g_status, " | no source", 20); return; }

    g_ready = true;
    LOG("ready hook=%d list=%d", !!up, !!F_all);
    for (;;) { Collect(); std::this_thread::sleep_for(std::chrono::milliseconds(11)); }
}

static jfloatArray Arr(JNIEnv* e, const std::vector<float>& v) {
    jfloatArray a = e->NewFloatArray((jsize)v.size());
    if (a && !v.empty()) e->SetFloatArrayRegion(a, 0, (jsize)v.size(), v.data());
    return a;
}

extern "C" {

JNIEXPORT jint JNICALL JNI_OnLoad(JavaVM*, void*) {
    std::thread(Worker).detach();
    return JNI_VERSION_1_6;
}

JNIEXPORT void JNICALL Java_com_stndsoft_Main_setScreen(JNIEnv*, jclass, jint w, jint h) {
    g_sw = w; g_sh = h; LOG("screen %d %d", w, h);
}
JNIEXPORT void JNICALL Java_com_stndsoft_Main_setFlag(JNIEnv*, jclass, jint f, jboolean on) {
    if (on) g_flags |= f; else g_flags &= ~f;
}
JNIEXPORT jboolean JNICALL Java_com_stndsoft_Main_flag(JNIEnv*, jclass, jint f) { return (g_flags & f) != 0; }
JNIEXPORT jboolean JNICALL Java_com_stndsoft_Main_isReady(JNIEnv*, jclass) { return g_ready; }
JNIEXPORT jstring JNICALL Java_com_stndsoft_Main_status(JNIEnv* e, jclass) { return e->NewStringUTF(g_status); }

JNIEXPORT jfloatArray JNICALL Java_com_stndsoft_Main_boxes(JNIEnv* e, jclass) {
    std::lock_guard<std::mutex> lk(g_mtx);
    return Arr(e, g_boxes);
}
JNIEXPORT jfloatArray JNICALL Java_com_stndsoft_Main_skeleton(JNIEnv* e, jclass) {
    std::lock_guard<std::mutex> lk(g_mtx);
    return Arr(e, g_skel);
}
JNIEXPORT jfloatArray JNICALL Java_com_stndsoft_Main_radar(JNIEnv* e, jclass) {
    std::lock_guard<std::mutex> lk(g_mtx);
    return Arr(e, g_radar);
}

}
