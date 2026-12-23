/* appmount.m -- synthetic /Applications entries over /hakios/apps with bindfs, then LaunchServices registration. */
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <unistd.h>

@interface LSApplicationWorkspace : NSObject
+ (instancetype)defaultWorkspace;
- (BOOL)registerApplication:(NSURL *)url;
@end
@interface LSApplicationProxy : NSObject
+ (instancetype)applicationProxyForIdentifier:(NSString *)identifier;
@property (readonly) NSURL *bundleURL;
@end

static void
synthetic(const char *path)
{
	if (sysctlbyname("kern.apfs_synthetic", NULL, NULL, (void *)path, strlen(path)) == 0) {
		printf("appmount: synthetic %s: ok\n", path);
	} else {
		printf("appmount: synthetic %s: %s\n", path, strerror(errno));
	}
}

static void
bindm(const char *from, const char *to)
{
	if (mount("bindfs", to, MNT_RDONLY, (void *)from) == 0) {
		printf("appmount: bindfs %s on %s: ok\n", from, to);
	} else {
		printf("appmount: bindfs %s on %s: %s\n", from, to, strerror(errno));
	}
}

static void
try_reg(const char *what, const char *path)
{
	LSApplicationWorkspace *ws = [LSApplicationWorkspace defaultWorkspace];
	BOOL ok = [ws registerApplication:[NSURL fileURLWithPath:@(path)]];
	LSApplicationProxy *p = [LSApplicationProxy applicationProxyForIdentifier:
	    strcmp(what, "map") == 0 ? @"com.anzupop.ios.map" : strcmp(what, "nfc") == 0 ? @"com.anzupop.ios.nfcreader" :
	    @"com.anzupop.ios.systemcheck"];
	printf("appmount: register %s (%s) -> %d, proxy path %s\n", what, path, ok, p.bundleURL.path.UTF8String ?: "(nil)");
}

int
main(void)
{
	dlopen("/System/Library/Frameworks/MobileCoreServices.framework/MobileCoreServices", RTLD_NOW);
	for (int i = 0; i < 120; i++) {
		if ([LSApplicationProxy applicationProxyForIdentifier:@"com.apple.Preferences"].bundleURL != nil) {
			printf("appmount: LaunchServices ready after %ds\n", i);
			break;
		}
		sleep(1);
	}
	synthetic("/Applications/HakiosApps");
	bindm("/hakios/apps", "/Applications/HakiosApps");
	synthetic("/Applications/Map.app");
	bindm("/hakios/apps/Map.app", "/Applications/Map.app");
	synthetic("/Applications/NFCReader.app");
	bindm("/hakios/apps/NFCReader.app", "/Applications/NFCReader.app");
	synthetic("/Applications/SystemCheck.app");
	bindm("/hakios/apps/SystemCheck.app", "/Applications/SystemCheck.app");
	synthetic("/Applications/StockPrefs.app");
	bindm("/Applications/Preferences.app", "/Applications/StockPrefs.app");
	bindm("/hakios/share/framework-overlay/MPSMatrix.framework",
	      "/System/Library/Frameworks/MetalPerformanceShaders.framework/Frameworks/MPSMatrix.framework");
	bindm("/hakios/share/framework-overlay/SpriteKit.framework", "/System/Library/Frameworks/SpriteKit.framework");
	bindm("/hakios/share/framework-overlay/CoreImage.framework", "/System/Library/Frameworks/CoreImage.framework");
	struct stat st;
	printf("appmount: /Applications/Map.app/Info.plist: %s\n",
	    stat("/Applications/Map.app/Info.plist", &st) == 0 ? "there" : strerror(errno));
	try_reg("map", "/Applications/Map.app");
	try_reg("map", "/Applications/HakiosApps/Map.app");
	try_reg("nfc", "/Applications/NFCReader.app");
	try_reg("systemcheck", "/Applications/SystemCheck.app");
	{
		LSApplicationWorkspace *ws = [LSApplicationWorkspace defaultWorkspace];
		BOOL ok = [ws registerApplication:[NSURL fileURLWithPath:@"/Applications/StockPrefs.app"]];
		printf("appmount: register stock-bindfs (/Applications/StockPrefs.app) -> %d\n", ok);
	}
	return 0;
}
