#import <Cocoa/Cocoa.h>
// Only the current process's Tk content view, never the screen.
int capture(const char *title,unsigned char *dest,int w,int h){
 @autoreleasepool {
  for(NSWindow *win in NSApp.windows){
   if(![win.title isEqualToString:[NSString stringWithUTF8String:title]])continue;
   NSView *view=win.contentView;
   NSBitmapImageRep *rep=[view bitmapImageRepForCachingDisplayInRect:view.bounds];
   if(!rep)return 0;
   [view cacheDisplayInRect:view.bounds toBitmapImageRep:rep];
   CGColorSpaceRef cs=CGColorSpaceCreateDeviceRGB();
   CGContextRef c=CGBitmapContextCreate(dest,w,h,8,w*4,cs,kCGImageAlphaNoneSkipLast);
   CGColorSpaceRelease(cs);
   if(!c)return 0;
   CGContextDrawImage(c,CGRectMake(0,0,w,h),rep.CGImage);
   CGContextRelease(c);
   return 1;
  }
  return 0;
 }
}
