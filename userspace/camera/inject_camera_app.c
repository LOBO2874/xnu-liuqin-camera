/*
 * libhakios-camapp.dylib: Camera.app's preview given a size (iOS 26/27; etc/inject.conf names Camera).
 *
 * The preview is an AVSpatialOverCaptureVideoPreviewLayer whose one sublayer shows the session's image queue
 * (contents a CASlotProxy). AVFoundation sizes that sublayer from the over-capture geometry: the wide camera's
 * frame within the ultra wide's, from their base zoom factors -- and there is one camera here, whose camera
 * information has no base zoom factor (cameracaptured's preview stitcher reads it as 0 too). The size came out
 * 0x0 at the layer's centre (a layer dump on com.hakios.layers, logs/041316-run.log in hakios-sm7325): the frames
 * reached the image queue about 8 a second, cameracaptured and the window server did their work, and the preview
 * was black. A sublayer of the preview layer given an empty or NaN size takes the preview layer's bounds instead:
 * the picture fills the preview, as AVLayerVideoGravityResizeAspectFill would with one camera.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <fcntl.h>
#include <math.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <ctype.h>
#include <dlfcn.h>
#include <mach-o/dyld.h>
#include "cam5_trace.h"

typedef struct { double x, y, w, h; } rect;

static void
say(const char *format, ...)
{
	char line[300];
	va_list ap;
	int fd;

	va_start(ap, format);
	vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) {
		write(fd, line, strlen(line));
		close(fd);
	}
}


static const char *
nsstr_utf8(id obj)
{
	if (!obj) return "nil";
	const char *p = ((const char *(*)(id, SEL))objc_msgSend)(obj, sel_registerName("UTF8String"));
	return p ? p : "?";
}

static BOOL
app_ret_no(__unused id self, __unused SEL sel)
{
	return NO;
}

static void
app_noop_set_bool(__unused id self, __unused SEL sel, __unused BOOL v)
{
}

static bool
app_types_is(Method m, const char *want)
{
	if (!m) return false;
	const char *t = method_getTypeEncoding(m);
	if (!t) return false;
	char out[16];
	size_t n = 0;
	for (; *t && n + 1 < sizeof(out); t++) {
		if (*t < '0' || *t > '9') out[n++] = *t;
	}
	out[n] = 0;
	return strcmp(out, want) == 0;
}

static bool
app_sel_matches_effect(const char *name)
{
	char low[192];
	size_t i = 0;
	for (; name[i] && i + 1 < sizeof(low); i++) low[i] = (char)tolower((unsigned char)name[i]);
	low[i] = 0;
	static const char *const kws[] = {
		"portrait", "backgroundblur", "backgroundreplacement", "studiolighting",
		"reactioneffect", "cinematic", "centerstage", "depthdata", "disparity",
		"semanticstyle", "smartstyle", "videoeffect", "personsegmentation",
		"stereovideo", "spatialovercapture", "digitalflash", "deferredphoto",
		"deepfusion", "zeroshutterlag", "responsivecapture", "focusblur",
		"calibrationdata", "overcapture", "continuitycamera", "deskview",
		"slomo", "slowmo", "panorama", "pano", "livephoto",
		"back1080p60", "back4k60", "back4k24", "back1080p24", "back4k25", "back1080p25",
		"720p240", "1080p120", "1080p240",
		NULL
	};
	for (int k = 0; kws[k]; k++) {
		if (strstr(low, kws[k]) != NULL) return true;
	}
	return false;
}

static void
app_disable_cls(Class cls, int *g, int *st)
{
	if (!cls) return;
	unsigned int n = 0;
	Method *ms = class_copyMethodList(cls, &n);
	for (unsigned int i = 0; i < n; i++) {
		const char *nm = sel_getName(method_getName(ms[i]));
		if (!nm || !app_sel_matches_effect(nm)) continue;
		if (strchr(nm, ':') == NULL && app_types_is(ms[i], "B@:")) {
			method_setImplementation(ms[i], (IMP)app_ret_no);
			(*g)++;
		} else if (strncmp(nm, "set", 3) == 0 && app_types_is(ms[i], "v@:B")) {
			method_setImplementation(ms[i], (IMP)app_noop_set_bool);
			(*st)++;
		}
	}
	if (ms) free(ms);
}

static bool
is_back_blocked_vcfg(long long cfg, long long dev)
{
	/* dev==0 is Back (CAMCaptureDeviceBack); keep Front (dev==1) unlocked */
	if (dev == 1) return false;
	/* Block 1080p60(1), 720p120(2), 720p240(3), 1080p120(4), 1080p240(8), 4k60(9), 4k24(10), 1080p25(11), 4k25(12), 4k120(13), 1080p24(14) */
	switch (cfg) {
	case 1: case 2: case 3: case 4: case 8:
	case 9: case 10: case 11: case 12: case 13: case 14:
		return true;
	default:
		return false;
	}
}

static BOOL (*orig_vcfg3)(id, SEL, long long, long long, long long);
static BOOL (*orig_vcfg6)(id, SEL, long long, long long, long long, BOOL, BOOL, long long);
static BOOL (*orig_vcfg7)(id, SEL, long long, long long, long long, BOOL, BOOL, BOOL, long long);

static BOOL
hook_vcfg3(id self, SEL sel, long long cfg, long long mode, long long dev)
{
	if (is_back_blocked_vcfg(cfg, dev)) return NO;
	return orig_vcfg3(self, sel, cfg, mode, dev);
}

static BOOL
hook_vcfg6(id self, SEL sel, long long cfg, long long mode, long long enc, BOOL ext, BOOL spatial, long long dev)
{
	if (is_back_blocked_vcfg(cfg, dev)) return NO;
	return orig_vcfg6(self, sel, cfg, mode, enc, ext, spatial, dev);
}

static BOOL
hook_vcfg7(id self, SEL sel, long long cfg, long long mode, long long enc, BOOL ext, BOOL spatial, BOOL extra, long long dev)
{
	if (is_back_blocked_vcfg(cfg, dev)) return NO;
	return orig_vcfg7(self, sel, cfg, mode, enc, ext, spatial, extra, dev);
}

static id
rewrite_hevc_format_dict(id fmt)
{
	if (!fmt || CFGetTypeID((CFTypeRef)fmt) != CFDictionaryGetTypeID()) return fmt;
	CFTypeRef codec = CFDictionaryGetValue((CFDictionaryRef)fmt, CFSTR("AVVideoCodecKey"));
	if (codec && CFGetTypeID(codec) == CFStringGetTypeID() &&
	    CFStringCompare((CFStringRef)codec, CFSTR("hvc1"), 0) == kCFCompareEqualTo) {
		CFMutableDictionaryRef m = CFDictionaryCreateMutableCopy(NULL, 0, (CFDictionaryRef)fmt);
		if (m) {
			CFDictionarySetValue(m, CFSTR("AVVideoCodecKey"), CFSTR("jpeg"));
			static int logged;
			if (!logged) { logged = 1; cam5_trace("photoSettings format hvc1 -> jpeg"); }
			return ((id (*)(id, SEL))objc_msgSend)((id)m, sel_registerName("autorelease"));
		}
	}
	return fmt;
}

static id (*orig_ps_with_fmt)(Class, SEL, id);
static void (*orig_capture_photo)(id, SEL, id, id);
static void (*orig_set_active_fmt)(id, SEL, id, bool, id);

static id
hook_ps_with_fmt(Class cls, SEL sel, id fmt)
{
	return orig_ps_with_fmt(cls, sel, rewrite_hevc_format_dict(fmt));
}

static void
hook_capture_photo(id self, SEL sel, id settings, id delegate)
{
	id avail = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("availablePhotoFileTypes"));
	id want = settings ? ((id (*)(id, SEL))objc_msgSend)(settings, sel_registerName("processedFileType")) : nil;
	long long uid = settings ? ((long long (*)(id, SEL))objc_msgSend)(settings, sel_registerName("uniqueID")) : -1;
	CFIndex n = avail ? CFArrayGetCount((CFArrayRef)avail) : 0;
	cam5_trace("capturePhoto want=%s uid=%lld avail_n=%ld", nsstr_utf8(want), uid, (long)n);
	orig_capture_photo(self, sel, settings, delegate);
}

static void
hook_set_active_fmt(id self, SEL sel, id fmt, bool reset, id preset)
{
	if (fmt == nil) {
		id fmts = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("formats"));
		CFIndex n = fmts ? CFArrayGetCount((CFArrayRef)fmts) : 0;
		if (n > 0) {
			fmt = (id)CFArrayGetValueAtIndex((CFArrayRef)fmts, 0);
		} else {
			return;
		}
	}
	orig_set_active_fmt(self, sel, fmt, reset, preset);
}

static void
try_hook_photo_output(void)
{
	static bool hooked_photo, hooked_ps, hooked_dev, hooked_eff, hooked_caps;
	if (!hooked_photo) {
		Class cls = objc_getClass("AVCapturePhotoOutput");
		if (cls) {
			hooked_photo = true;
			Method m = class_getInstanceMethod(cls, sel_registerName("capturePhotoWithSettings:delegate:"));
			if (m) orig_capture_photo = (void (*)(id, SEL, id, id))method_setImplementation(m, (IMP)hook_capture_photo);
		}
	}
	if (!hooked_ps) {
		Class pcls = objc_getClass("AVCapturePhotoSettings");
		if (pcls) {
			hooked_ps = true;
			Method m1 = class_getClassMethod(pcls, sel_registerName("photoSettingsWithFormat:"));
			if (m1) orig_ps_with_fmt = (id (*)(Class, SEL, id))method_setImplementation(m1, (IMP)hook_ps_with_fmt);
		}
	}
	if (!hooked_dev) {
		Class dcls = objc_getClass("AVCaptureFigVideoDevice");
		if (!dcls) dcls = objc_getClass("AVCaptureDevice");
		if (dcls) {
			Method m = class_getInstanceMethod(dcls, sel_registerName("_setActiveFormat:resetVideoZoomFactorAndMinMaxFrameDurations:sessionPreset:"));
			if (m) {
				hooked_dev = true;
				orig_set_active_fmt = (void (*)(id, SEL, id, bool, id))method_setImplementation(m, (IMP)hook_set_active_fmt);
			}
		}
	}
	if (!hooked_eff && objc_getClass("AVCaptureDeviceFormat") != NULL) {
		hooked_eff = true;
		static const char *const acls[] = {
			"AVCaptureDeviceFormat", "AVCaptureDevice", "AVCaptureFigVideoDevice",
			"AVCaptureVideoPreviewLayer", "AVCapturePhotoOutput", NULL
		};
		int g = 0, st = 0;
		for (int i = 0; acls[i]; i++) {
			Class c = objc_getClass(acls[i]);
			if (c) {
				app_disable_cls(c, &g, &st);
				app_disable_cls(object_getClass((id)c), &g, &st);
			}
		}
		cam5_trace("app disabled effect getters=%d setters=%d", g, st);
	}
	if (!hooked_caps && objc_getClass("CAMCaptureCapabilities") != NULL) {
		hooked_caps = true;
		Class c = objc_getClass("CAMCaptureCapabilities");
		int g = 0, st = 0;
		app_disable_cls(c, &g, &st);
		app_disable_cls(object_getClass((id)c), &g, &st);
		unsigned int mn = 0;
		Method *ms = class_copyMethodList(c, &mn);
		int vhooks = 0;
		for (unsigned int i = 0; i < mn; i++) {
			const char *nm = sel_getName(method_getName(ms[i]));
			if (!nm || strstr(nm, "SupportedVideoConfiguration") == NULL) continue;
			int colons = 0;
			for (const char *q = nm; *q; q++) if (*q == ':') colons++;
			cam5_trace("vcfg_sel colons=%d sel=%s", colons, nm);
			if (colons == 3 && !orig_vcfg3) {
				orig_vcfg3 = (BOOL (*)(id, SEL, long long, long long, long long))method_setImplementation(ms[i], (IMP)hook_vcfg3);
				vhooks++;
			} else if (colons == 6 && !orig_vcfg6) {
				orig_vcfg6 = (BOOL (*)(id, SEL, long long, long long, long long, BOOL, BOOL, long long))method_setImplementation(ms[i], (IMP)hook_vcfg6);
				vhooks++;
			} else if (colons == 7 && !orig_vcfg7) {
				orig_vcfg7 = (BOOL (*)(id, SEL, long long, long long, long long, BOOL, BOOL, BOOL, long long))method_setImplementation(ms[i], (IMP)hook_vcfg7);
				vhooks++;
			}
		}
		if (ms) free(ms);
		cam5_trace("caps disabled getters=%d setters=%d vhooks=%d", g, st, vhooks);
	}
}

static void
app_image_added(__unused const struct mach_header *h, __unused intptr_t slide)
{
	try_hook_photo_output();
}

static void
camapp_uncaught_exception(id exc)
{
	const char *name = "?";
	const char *reason = "?";
	if (exc != nil) {
		id ns_name = ((id (*)(id, SEL))objc_msgSend)(exc, sel_registerName("name"));
		id ns_reason = ((id (*)(id, SEL))objc_msgSend)(exc, sel_registerName("reason"));
		if (ns_name != nil) {
			const char *p = ((const char *(*)(id, SEL))objc_msgSend)(ns_name, sel_registerName("UTF8String"));
			if (p) name = p;
		}
		if (ns_reason != nil) {
			const char *p = ((const char *(*)(id, SEL))objc_msgSend)(ns_reason, sel_registerName("UTF8String"));
			if (p) reason = p;
		}
	}
	cam5_trace("CAMERA_EXC name=%s reason=%.180s", name, reason);
}

static Class preview_class;

static bool
usable(rect r)
{
	return isfinite(r.x) && isfinite(r.y) && isfinite(r.w) && isfinite(r.h) && r.w > 0 && r.h > 0;
}

static void (*original_set_bounds)(id, SEL, rect);
static void (*original_set_frame)(id, SEL, rect);

static bool
is_preview(id layer)
{
	for (Class c = object_getClass(layer); c != Nil; c = class_getSuperclass(c)) {
		if (c == preview_class) {
			return true;
		}
	}
	return false;
}

static bool
fix(id self, rect *r, const char *what)
{
	static int told;
	id super;
	rect bounds;

	if (usable(*r) || preview_class == Nil) {
		return false;
	}
	super = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("superlayer"));
	if (super == nil || !is_preview(super)) {
		return false;
	}
	bounds = ((rect (*)(id, SEL))objc_msgSend)(super, sel_registerName("bounds"));
	if (!usable(bounds)) {
		return false;
	}
	if (!told) {
		told = 1;
		say("hakios: Camera: the preview's picture layer was given %s %g,%g %gx%g: the preview layer's %gx%g instead\n", what,
		    r->x, r->y, r->w, r->h, bounds.w, bounds.h);
	}
	*r = bounds;
	return true;
}

static void
set_bounds(id self, SEL sel, rect r)
{
	(void)fix(self, &r, "bounds");
	original_set_bounds(self, sel, r);
}

static void
set_frame(id self, SEL sel, rect r)
{
	(void)fix(self, &r, "frame");
	original_set_frame(self, sel, r);
}

/*
 * And where AVFoundation gives the sublayer no size at all (it stays at its first, 0x0), at the preview layer's
 * layout: each sublayer without a usable size gets the preview layer's bounds, centred.
 */
typedef void (*layout_fn)(id, SEL);
static layout_fn original_layouts[2];
static Class layout_classes[2];

static void
fix_sublayers(id self)
{
	static int told;
	rect bounds = ((rect (*)(id, SEL))objc_msgSend)(self, sel_registerName("bounds"));
	id sublayers = ((id (*)(id, SEL))objc_msgSend)(self, sel_registerName("sublayers"));
	long count = sublayers != nil ? ((long (*)(id, SEL))objc_msgSend)(sublayers, sel_registerName("count")) : 0;

	if (!usable(bounds)) {
		return;
	}
	for (long i = 0; i < count; i++) {
		id sub = ((id (*)(id, SEL, long))objc_msgSend)(sublayers, sel_registerName("objectAtIndex:"), i);
		rect b = ((rect (*)(id, SEL))objc_msgSend)(sub, sel_registerName("bounds"));
		struct { double x, y; } centre = { bounds.x + bounds.w / 2, bounds.y + bounds.h / 2 };

		if (usable(b)) {
			continue;
		}
		if (told < 3) {
			told++;
			say("hakios: Camera: the preview's sublayer %s had bounds %g,%g %gx%g at layout: the preview's %gx%g instead\n",
			    object_getClassName(sub), b.x, b.y, b.w, b.h, bounds.w, bounds.h);
		}
		original_set_bounds(sub, sel_registerName("setBounds:"), (rect){ 0, 0, bounds.w, bounds.h });
		((void (*)(id, SEL, typeof(centre)))objc_msgSend)(sub, sel_registerName("setPosition:"), centre);
	}
}

static void
layout_0(id self, SEL sel)
{
	original_layouts[0](self, sel);
	fix_sublayers(self);
}

static void
layout_1(id self, SEL sel)
{
	original_layouts[1](self, sel);
	fix_sublayers(self);
}

typedef void (*add_fn)(id, SEL, id);
typedef void (*insert_fn)(id, SEL, id, unsigned);
static add_fn original_add;
static insert_fn original_insert;

static void
add_sublayer(id self, SEL sel, id layer)
{
	original_add(self, sel, layer);
	fix_sublayers(self);
}

static void
insert_sublayer(id self, SEL sel, id layer, unsigned index)
{
	original_insert(self, sel, layer, index);
	fix_sublayers(self);
}

static void
hook_layout(void)
{
	static const char *const names[2] = { "AVCaptureVideoPreviewLayer", "AVSpatialOverCaptureVideoPreviewLayer" };
	static const IMP with[2] = { (IMP)layout_0, (IMP)layout_1 };
	SEL layout = sel_registerName("layoutSublayers");

	for (int i = 0; i < 2; i++) {
		Class c = objc_getClass(names[i]);
		Method m = c != Nil ? class_getInstanceMethod(c, layout) : NULL;

		if (m == NULL) {
			continue;
		}
		/* (a method of its own, or one it inherits: the latter is added to the class, not replaced in CALayer) */
		if (class_addMethod(c, layout, with[i], method_getTypeEncoding(m))) {
			original_layouts[i] = (layout_fn)method_getImplementation(m);
		} else {
			original_layouts[i] = (layout_fn)method_setImplementation(m, with[i]);
		}
		layout_classes[i] = c;
	}
	{
		Class c = objc_getClass("AVCaptureVideoPreviewLayer");
		SEL add = sel_registerName("addSublayer:"), insert = sel_registerName("insertSublayer:atIndex:");
		Method a = c != Nil ? class_getInstanceMethod(c, add) : NULL, n = c != Nil ? class_getInstanceMethod(c, insert) : NULL;

		if (a != NULL) {
			original_add = (add_fn)method_getImplementation(a);
			if (!class_addMethod(c, add, (IMP)add_sublayer, method_getTypeEncoding(a))) {
				original_add = (add_fn)method_setImplementation(a, (IMP)add_sublayer);
			}
		}
		if (n != NULL) {
			original_insert = (insert_fn)method_getImplementation(n);
			if (!class_addMethod(c, insert, (IMP)insert_sublayer, method_getTypeEncoding(n))) {
				original_insert = (insert_fn)method_setImplementation(n, (IMP)insert_sublayer);
			}
		}
	}
}

__attribute__((constructor))
static void
camera_app_init(void)
{
	const char *name = getprogname();
	Class layer = objc_getClass("CALayer");
	Method bounds, frame;

	cam5_trace("app ctor name=%s layer=%d", name ? name : "?", layer != Nil);
	if (name == NULL || strcmp(name, "Camera") != 0 || layer == Nil) {
		return;
	}
	preview_class = objc_getClass("AVCaptureVideoPreviewLayer");
	bounds = class_getInstanceMethod(layer, sel_registerName("setBounds:"));
	frame = class_getInstanceMethod(layer, sel_registerName("setFrame:"));
	if (preview_class == Nil || bounds == NULL || frame == NULL) {
		say("hakios: Camera: no AVCaptureVideoPreviewLayer or CALayer setters here: the preview is left alone\n");
		return;
	}
	original_set_bounds = (void (*)(id, SEL, rect))method_setImplementation(bounds, (IMP)set_bounds);
	original_set_frame = (void (*)(id, SEL, rect))method_setImplementation(frame, (IMP)set_frame);
	hook_layout();
	try_hook_photo_output();
	_dyld_register_func_for_add_image(app_image_added);
	{
		void (*set_handler)(void (*)(id)) = dlsym(RTLD_DEFAULT, "NSSetUncaughtExceptionHandler");
		if (set_handler) {
			set_handler(camapp_uncaught_exception);
		}
	}
	cam5_trace("app preview hooks ready");
	say("hakios: Camera: a sublayer of the preview layer without a size takes the preview's\n");
}
