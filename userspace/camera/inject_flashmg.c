#include <CoreFoundation/CoreFoundation.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <libkern/OSCacheControl.h>
#include <mach/mach.h>
#include <mach/vm_map.h>
#include <ptrauth.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

extern CFTypeRef MGCopyAnswerWithError(CFStringRef key, void *unused, int *error) __attribute__((weak_import));

static void
fsay(const char *s)
{
	int fd = open("/dev/console", O_WRONLY | O_NOCTTY);
	if (fd >= 0) {
		(void)write(fd, s, strlen(s));
		close(fd);
	}
}

static bool
is_flash_key(CFStringRef key)
{
	if (!key || CFGetTypeID(key) != CFStringGetTypeID()) return false;
	char buf[128];
	if (CFStringGetCString(key, buf, sizeof(buf), kCFStringEncodingUTF8)) {
		char low[128];
		size_t i = 0;
		for (; buf[i] && i + 1 < sizeof(low); i++) {
			char c = buf[i];
			low[i] = (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c;
		}
		low[i] = 0;
		if (strstr(low, "flash") || strstr(low, "torch")) {
			char msg[192];
			snprintf(msg, sizeof(msg), "hakios: flashmg: key=%s\n", buf);
			fsay(msg);
		}
	}
	return CFStringCompare(key, CFSTR("camera-flash"), 0) == kCFCompareEqualTo ||
	       CFStringCompare(key, CFSTR("CameraFlashCapability"), 0) == kCFCompareEqualTo ||
	       CFStringCompare(key, CFSTR("RearFacingCameraFlashCapability"), 0) == kCFCompareEqualTo ||
	       CFStringCompare(key, CFSTR("flashlight"), 0) == kCFCompareEqualTo;
}

static bool logged_hit;

static bool
our_MGGetBoolAnswer(CFStringRef key)
{
	if (is_flash_key(key)) {
		if (!logged_hit) {
			logged_hit = true;
			fsay("hakios: flashmg: MGGetBoolAnswer(flash) -> true\n");
		}
		return true;
	}
	CFTypeRef ans = MGCopyAnswerWithError(key, NULL, NULL);
	bool yes = (ans != NULL && ans == kCFBooleanTrue);
	if (ans) CFRelease(ans);
	return yes;
}

static CFTypeRef
our_MGCopyAnswer(CFStringRef key)
{
	if (is_flash_key(key)) {
		if (!logged_hit) {
			logged_hit = true;
			fsay("hakios: flashmg: MGCopyAnswer(flash) -> true\n");
		}
		return kCFBooleanTrue;
	}
	return MGCopyAnswerWithError(key, NULL, NULL);
}

static bool
patch_fn(const char *name, const void *to)
{
	void *at = dlsym(RTLD_DEFAULT, name);
	if (!at) return false;
	uint64_t where = (uint64_t)(uintptr_t)ptrauth_strip(at, ptrauth_key_function_pointer);
	uint64_t target = (uint64_t)(uintptr_t)ptrauth_strip(to, ptrauth_key_function_pointer);
	uint32_t words[4] = { 0x58000050, 0xd61f0200, (uint32_t)target, (uint32_t)(target >> 32) };
	vm_address_t page = (vm_address_t)(where & ~(uint64_t)0x3fff);
	vm_size_t len = (where + sizeof(words) > page + 0x4000) ? 0x8000 : 0x4000;
	if (vm_protect(mach_task_self(), page, len, false, VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY) != KERN_SUCCESS) {
		return false;
	}
	memcpy((void *)(uintptr_t)where, words, sizeof(words));
	sys_icache_invalidate((void *)(uintptr_t)where, sizeof(words));
	vm_protect(mach_task_self(), page, len, false, VM_PROT_READ | VM_PROT_EXECUTE);
	return true;
}

__attribute__((constructor))
static void
flashmg_init(void)
{
	if (access("/dev/hakios-torch", W_OK) != 0) return;
	if (dlsym(RTLD_DEFAULT, "MGCopyAnswerWithError") == NULL) {
		fsay("hakios: flashmg: no MGCopyAnswerWithError\n");
		return;
	}
	CFTypeRef orig = MGCopyAnswerWithError(CFSTR("camera-flash"), NULL, NULL);
	int orig_yes = (orig != NULL && orig == kCFBooleanTrue) ? 1 : 0;
	if (orig) CFRelease(orig);
	bool ok1 = patch_fn("MGCopyAnswer", (const void *)our_MGCopyAnswer);
	bool ok2 = patch_fn("MGGetBoolAnswer", (const void *)our_MGGetBoolAnswer);
	char buf[160];
	snprintf(buf, sizeof(buf), "hakios: flashmg: orig(camera-flash)=%d patched=(%d,%d)\n", orig_yes, ok1, ok2);
	fsay(buf);
}
