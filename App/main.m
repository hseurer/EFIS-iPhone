// main.m - the iPhone side: sensors in, pixels and haptics out.
// All flight logic is in Core/ and has no iOS dependency.
#import <UIKit/UIKit.h>
#import <CoreMotion/CoreMotion.h>
#import <CoreLocation/CoreLocation.h>
#import <QuartzCore/QuartzCore.h>
#include "efis.h"

static NSString *const kSettings = @"efis.settings.v3";

static void saveSettings(void) {
    NSData *d = [NSData dataWithBytes:efis_settings() length:sizeof(settings_t)];
    [[NSUserDefaults standardUserDefaults] setObject:d forKey:kSettings];
}

#pragma mark - Direct-To list

@interface DirectController : UITableViewController <UISearchBarDelegate>
@end

@implementation DirectController {
    UISegmentedControl *_kind;              // airports, VORs, waypoints: separate lists and searches
    UISegmentedControl *_which;             // waypoints only: all, VFR, IFR
    UIView *_header;
    UISearchBar *_bar;
    NSMutableArray<NSValue *> *_rows;       // waypoint_t
    double _lat, _lon;
    BOOL _pos;
}

- (void)viewDidLoad {
    [super viewDidLoad];
    self.overrideUserInterfaceStyle = UIUserInterfaceStyleDark;
    _rows = [NSMutableArray array];
    _pos = efis_position(&_lat, &_lon);
    UISearchBar *bar = [[UISearchBar alloc] initWithFrame:CGRectMake(0, 0, self.view.bounds.size.width, 56)];
    bar.delegate = self;
    _bar = bar;
    bar.placeholder = @"Ident, name, or 45.540 -122.950";
    bar.autocorrectionType = UITextAutocorrectionTypeNo;
    bar.autocapitalizationType = UITextAutocapitalizationTypeAllCharacters;
    bar.keyboardType = UIKeyboardTypeNumbersAndPunctuation;
    bar.autoresizingMask = UIViewAutoresizingFlexibleWidth;
    _which = [[UISegmentedControl alloc] initWithItems:@[@"All", @"VFR", @"IFR"]];
    _which.frame = CGRectMake(12, 58, self.view.bounds.size.width - 24, 34);
    _which.autoresizingMask = UIViewAutoresizingFlexibleWidth;
    _which.selectedSegmentIndex = MAX(0, MIN(2, [NSUserDefaults.standardUserDefaults integerForKey:@"efis.direct.which"]));
    [_which addTarget:self action:@selector(kindChanged) forControlEvents:UIControlEventValueChanged];
    _header = [[UIView alloc] initWithFrame:CGRectMake(0, 0, self.view.bounds.size.width, 56)];
    [_header addSubview:bar];
    [_header addSubview:_which];
    self.tableView.rowHeight = 58;
    self.tableView.keyboardDismissMode = UIScrollViewKeyboardDismissModeOnDrag;
    _kind = [[UISegmentedControl alloc] initWithItems:@[@"Airports", @"VORs", @"Waypoints"]];
    _kind.selectedSegmentIndex = MAX(0, MIN(2, [NSUserDefaults.standardUserDefaults integerForKey:@"efis.direct.kind"]));
    [_kind addTarget:self action:@selector(kindChanged) forControlEvents:UIControlEventValueChanged];
    self.navigationItem.titleView = _kind;
    self.navigationItem.rightBarButtonItem =
        [[UIBarButtonItem alloc] initWithBarButtonSystemItem:UIBarButtonSystemItemCancel target:self action:@selector(cancel)];
    [self showFilter];
    [self fill:@""];
}

// the VFR / IFR filter only appears with the waypoint list
- (void)showFilter {
    BOOL fixes = _kind.selectedSegmentIndex == 2;
    _which.hidden = !fixes;
    _header.frame = CGRectMake(0, 0, self.view.bounds.size.width, fixes ? 100 : 56);
    self.tableView.tableHeaderView = _header;       // reassigned so the table takes the new height
}

- (void)kindChanged {
    [NSUserDefaults.standardUserDefaults setInteger:_kind.selectedSegmentIndex forKey:@"efis.direct.kind"];
    [NSUserDefaults.standardUserDefaults setInteger:_which.selectedSegmentIndex forKey:@"efis.direct.which"];
    [self showFilter];
    [self fill:_bar.text ?: @""];
}

- (void)cancel { [self dismissViewControllerAnimated:YES completion:nil]; }

- (void)add:(waypoint_t)w { [_rows addObject:[NSValue valueWithBytes:&w objCType:@encode(waypoint_t)]]; }

// "45.540 -122.950", or degrees and minutes "45 32.4 N 122 57.0 W"
- (BOOL)coordinates:(NSString *)text into:(waypoint_t *)w {
    NSScanner *s = [NSScanner scannerWithString:text.uppercaseString];
    s.charactersToBeSkipped = [NSCharacterSet characterSetWithCharactersInString:@" ,\u00b0'\"NSEW"];
    double v[4];
    int n = 0;
    while (n < 4 && [s scanDouble:&v[n]]) n++;
    if (!s.isAtEnd || (n != 2 && n != 4)) return NO;
    double la = n == 2 ? v[0] : fabs(v[0]) + v[1] / 60, lo = n == 2 ? v[1] : fabs(v[2]) + v[3] / 60;
    if (n == 4 && (v[1] < 0 || v[1] >= 60 || v[3] < 0 || v[3] >= 60)) return NO;
    NSString *u = text.uppercaseString;
    if (n == 4) {
        if (v[0] < 0) la = -la;
        if (v[2] < 0) lo = -lo;
    }
    if ([u containsString:@"S"]) la = -fabs(la);
    if ([u containsString:@"W"]) lo = -fabs(lo);
    if (fabs(la) > 89 || fabs(lo) > 180) return NO;
    memset(w, 0, sizeof *w);
    strcpy(w->ident, "USER");
    snprintf(w->name, sizeof w->name, "%.4f%c %.4f%c", fabs(la), la < 0 ? 'S' : 'N', fabs(lo), lo < 0 ? 'W' : 'E');
    w->lat = la;
    w->lon = lo;
    return YES;
}

- (void)fill:(NSString *)text {
    [_rows removeAllObjects];
    NSString *q = [text stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceCharacterSet]];
    int idx[50], n = 0;
    int kind = (int)_kind.selectedSegmentIndex, which = (int)_which.selectedSegmentIndex;
    waypoint_t w;
    if (q.length == 0) {
        if (_pos) n = kind == 2 ? db_fix_nearest(_lat, _lon, which, idx, 50)
                    : kind == 1 ? db_vor_nearest(_lat, _lon, idx, 50) : db_nearest(_lat, _lon, idx, 50);
    } else {
        if ([self coordinates:q into:&w]) [self add:w];
        const char *c = [q cStringUsingEncoding:NSASCIIStringEncoding];
        if (c) n = kind == 2 ? db_fix_search(c, which, idx, 50) : kind == 1 ? db_vor_search(c, idx, 50) : db_search(c, idx, 50);
    }
    for (int i = 0; i < n; i++) [self add:kind == 2 ? db_fix(idx[i]) : kind == 1 ? db_vor(idx[i]) : db_airport(idx[i])];
    [self.tableView reloadData];
    if (_rows.count) [self.tableView scrollToRowAtIndexPath:[NSIndexPath indexPathForRow:0 inSection:0]
                                           atScrollPosition:UITableViewScrollPositionBottom animated:NO];
}

- (void)searchBar:(UISearchBar *)bar textDidChange:(NSString *)text { [self fill:text]; }
- (void)searchBarSearchButtonClicked:(UISearchBar *)bar { [bar resignFirstResponder]; }

- (NSInteger)tableView:(UITableView *)tv numberOfRowsInSection:(NSInteger)s { return (NSInteger)MAX(_rows.count, 1u); }

- (UITableViewCell *)tableView:(UITableView *)tv cellForRowAtIndexPath:(NSIndexPath *)ip {
    UITableViewCell *c = [tv dequeueReusableCellWithIdentifier:@"w"];
    if (!c) c = [[UITableViewCell alloc] initWithStyle:UITableViewCellStyleSubtitle reuseIdentifier:@"w"];
    if (_rows.count == 0) {
        c.textLabel.text = _pos ? @"No match" : @"No GPS position yet";
        c.detailTextLabel.text = _pos ? _kind.selectedSegmentIndex == 2 ? @"FAA waypoints, by identifier" : @"US, Canada and Mexico only" : @"Type an identifier or name";
        return c;
    }
    waypoint_t w;
    [_rows[(NSUInteger)ip.row] getValue:&w size:sizeof w];
    c.textLabel.font = [UIFont boldSystemFontOfSize:20];
    c.detailTextLabel.font = [UIFont systemFontOfSize:15];
    NSString *where = @"";
    if (_pos) {
        double nm, brg;
        nav_vector(_lat, _lon, w.lat, w.lon, &nm, &brg);
        int b = (int)(efis_shown_bearing(brg) + 0.5) % 360;
        where = [NSString stringWithFormat:@"   %03d\u00b0  %.1f NM", b ? b : 360, nm];
    }
    c.textLabel.text = [NSString stringWithFormat:@"%s%@", w.ident, where];
    c.detailTextLabel.text = w.khz
        ? [NSString stringWithFormat:@"%s   %.2f   %s", w.name, w.khz / 1000.0, (const char *[]){"VOR", "VOR-DME", "VORTAC"}[w.type % 3]]
        : [NSString stringWithFormat:@"%s", w.name];
    return c;
}

- (void)tableView:(UITableView *)tv didSelectRowAtIndexPath:(NSIndexPath *)ip {
    if (_rows.count == 0) return;
    waypoint_t w;
    [_rows[(NSUInteger)ip.row] getValue:&w size:sizeof w];
    efis_direct(&w);
    [self dismissViewControllerAnimated:YES completion:nil];
}
@end

#pragma mark - Charts

// FAA chart tiles from the FAA's public map service, kept in the app's own storage.
// Everything here runs on the main queue except file reading and picture decoding.
static NSString *const kService = @"https://tiles.arcgis.com/tiles/ssFJjBXIUyZDrSYZ/arcgis/rest/services";
static NSString *const kChartName[CH_COUNT] = { @"VFR_Sectional", @"IFR_AreaLow" };

@interface ChartStore : NSObject
@property (nonatomic, copy) void (^changed)(void);      // a new edition replaced one that had tiles stored
- (void)refresh;
- (void)pump;
- (void)storeFrom:(CLLocationCoordinate2D)a to:(CLLocationCoordinate2D)b ends:(double)ends
         progress:(void (^)(int done, int total, int failed, BOOL finished))progress;
- (void)stop;
- (void)erase;
@end

@implementation ChartStore {
    NSURLSession *_net;
    dispatch_queue_t _work;
    NSString *_root, *_key[CH_COUNT], *_old[CH_COUNT];
    int _busy, _job;
    BOOL _asking;
    double _asked;
    tile_t *_list;
    int _count, _next, _done, _failed;
    void (^_progress)(int, int, int, BOOL);
}

- (instancetype)init {
    if ((self = [super init])) {
        NSURLSessionConfiguration *c = NSURLSessionConfiguration.ephemeralSessionConfiguration;
        c.timeoutIntervalForRequest = 8;
        c.HTTPMaximumConnectionsPerHost = 4;
        _net = [NSURLSession sessionWithConfiguration:c];
        _work = dispatch_queue_create("charts", DISPATCH_QUEUE_CONCURRENT);
        _root = [NSSearchPathForDirectoriesInDomains(NSApplicationSupportDirectory, NSUserDomainMask, YES).firstObject
                 stringByAppendingPathComponent:@"charts"];
        [NSFileManager.defaultManager createDirectoryAtPath:_root withIntermediateDirectories:YES attributes:nil error:nil];
        // the charts can always be fetched again, so leave them out of phone backups
        [[NSURL fileURLWithPath:_root] setResourceValue:@YES forKey:NSURLIsExcludedFromBackupKey error:nil];
        for (int i = 0; i < CH_COUNT; i++) {
            NSUserDefaults *d = NSUserDefaults.standardUserDefaults;
            _key[i] = [d stringForKey:[NSString stringWithFormat:@"efis.chart.key.%d", i]];
            _old[i] = [d stringForKey:[NSString stringWithFormat:@"efis.chart.old.%d", i]];
            efis_chart_date(i, [d stringForKey:[NSString stringWithFormat:@"efis.chart.date.%d", i]].UTF8String);
        }
        [self refresh];
    }
    return self;
}

- (NSString *)folder:(int)chart key:(NSString *)key {
    return [[_root stringByAppendingPathComponent:kChartName[chart]] stringByAppendingPathComponent:key];
}
- (NSString *)file:(tile_t)t key:(NSString *)key {
    return key ? [[self folder:t.chart key:key] stringByAppendingPathComponent:[NSString stringWithFormat:@"%d_%d_%d.jpg", t.z, t.x, t.y]] : nil;
}

// Ask which edition is being served.  Its key changes each time the FAA posts new charts.
- (void)refresh {
    double now = CACurrentMediaTime();
    if (_asking || (_asked > 0 && now - _asked < 20)) return;
    _asking = YES;
    _asked = now;
    NSURL *u = [NSURL URLWithString:[kService stringByAppendingString:@"?f=json"]];
    [[_net dataTaskWithURL:u completionHandler:^(NSData *data, NSURLResponse *r, NSError *e) {
        id j = data ? [NSJSONSerialization JSONObjectWithData:data options:0 error:nil] : nil;
        dispatch_async(dispatch_get_main_queue(), ^{
            self->_asking = NO;
            if ([j isKindOfClass:NSDictionary.class]) [self editions:j];
        });
    }] resume];
}

- (void)editions:(NSDictionary *)j {
    NSArray *list = j[@"services"];
    if (![list isKindOfClass:NSArray.class]) return;
    NSUserDefaults *d = NSUserDefaults.standardUserDefaults;
    BOOL replaced = NO, first = NO;
    for (NSDictionary *s in list) {
        if (![s isKindOfClass:NSDictionary.class]) continue;
        for (int i = 0; i < CH_COUNT; i++) {
            if (![s[@"name"] isEqual:kChartName[i]]) continue;
            NSString *k = [NSString stringWithFormat:@"%@", s[@"cacheKey"]];
            NSCharacterSet *odd = NSCharacterSet.alphanumericCharacterSet.invertedSet;      // it becomes a folder name
            if (k.length < 4 || k.length > 64 || [k rangeOfCharacterFromSet:odd].location != NSNotFound) continue;
            double ms = [NSString stringWithFormat:@"%@", s[@"created"]].doubleValue;
            NSDateFormatter *f = [NSDateFormatter new];
            f.locale = [NSLocale localeWithLocaleIdentifier:@"en_US_POSIX"];
            f.dateFormat = @"yyyy-MM-dd";
            NSString *date = ms > 1e12 ? [f stringFromDate:[NSDate dateWithTimeIntervalSince1970:ms / 1000]] : @"";
            efis_chart_date(i, date.UTF8String);
            [d setObject:date forKey:[NSString stringWithFormat:@"efis.chart.date.%d", i]];
            if ([k isEqualToString:_key[i]]) continue;
            NSFileManager *fm = NSFileManager.defaultManager;
            if (_key[i]) {
                if ([fm contentsOfDirectoryAtPath:[self folder:i key:_key[i]] error:nil].count) {
                    // keep the last edition as a marked stand-in, drop anything older
                    if (_old[i]) [fm removeItemAtPath:[self folder:i key:_old[i]] error:nil];
                    _old[i] = _key[i];
                    [d setObject:_old[i] forKey:[NSString stringWithFormat:@"efis.chart.old.%d", i]];
                    replaced = YES;
                }
            } else first = YES;
            _key[i] = k;
            [d setObject:k forKey:[NSString stringWithFormat:@"efis.chart.key.%d", i]];
            [fm createDirectoryAtPath:[self folder:i key:k] withIntermediateDirectories:YES attributes:nil error:nil];
        }
    }
    if (replaced || first) map_forget();
    if (replaced && self.changed) self.changed();
}

// result TILE_OK leaves the data in *out
- (void)fetch:(tile_t)t key:(NSString *)key then:(void (^)(int result, NSData *data))then {
    NSString *path = [self file:t key:key];
    NSURL *u = [NSURL URLWithString:[NSString stringWithFormat:@"%@/%@/MapServer/tile/%d/%d/%d?cacheKey=%@",
                                     kService, kChartName[t.chart], t.z, t.y, t.x, key]];
    [[_net dataTaskWithURL:u completionHandler:^(NSData *data, NSURLResponse *r, NSError *e) {
        NSInteger code = [r isKindOfClass:NSHTTPURLResponse.class] ? ((NSHTTPURLResponse *)r).statusCode : 0;
        const unsigned char *b = data.bytes;
        BOOL picture = code == 200 && data.length > 100 && ((b[0] == 0xFF && b[1] == 0xD8) || (b[0] == 0x89 && b[1] == 'P'));
        if (picture) [data writeToFile:path options:NSDataWritingAtomic error:nil];
        then(picture ? TILE_OK : code == 404 ? TILE_NONE : TILE_FAIL, picture ? data : nil);
    }] resume];
}

// JPEG to 256 x 256 BGRX; any queue
static void decode(NSData *data, tile_t t, int result, void (^give)(int, const uint32_t *)) {
    uint32_t *px = NULL;
    UIImage *pic = data ? [UIImage imageWithData:data] : nil;
    CGImageRef im = CGImageRetain(pic.CGImage);
    if (im) {
        px = calloc(256 * 256, 4);
        CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        CGContextRef c = CGBitmapContextCreate(px, 256, 256, 8, 1024, cs, (uint32_t)kCGImageAlphaNoneSkipFirst | (uint32_t)kCGBitmapByteOrder32Little);
        CGColorSpaceRelease(cs);
        if (c) { CGContextDrawImage(c, CGRectMake(0, 0, 256, 256), im); CGContextRelease(c); }
        CGImageRelease(im);
    }
    dispatch_async(dispatch_get_main_queue(), ^{
        give(px ? result : result == TILE_NONE ? TILE_NONE : TILE_FAIL, px);
        free(px);
    });
}

// Called every frame: starts loading what the map is waiting for.
- (void)pump {
    tile_t t;
    while (_busy < 24 && map_want(&t)) {
        tile_t q = t;
        NSString *key = _key[q.chart], *path = [self file:q key:key], *old = [self file:q key:_old[q.chart]];
        _busy++;
        void (^give)(int, const uint32_t *) = ^(int result, const uint32_t *px) {
            self->_busy--;
            BOOL same = key == self->_key[q.chart] || [key isEqualToString:self->_key[q.chart]];
            map_put(q, same ? result : TILE_FAIL, px);
            if (result == TILE_FAIL || result == TILE_OLD) [self refresh];
        };
        void (^standIn)(int) = ^(int result) {          // the last edition if we have it, shown as old
            NSData *d = old ? [NSData dataWithContentsOfFile:old] : nil;
            decode(d, q, d ? TILE_OLD : result, give);
        };
        dispatch_async(_work, ^{
            NSData *d = path ? [NSData dataWithContentsOfFile:path] : nil;
            if (d) { decode(d, q, TILE_OK, give); return; }
            if (!key) { standIn(TILE_FAIL); return; }
            [self fetch:q key:key then:^(int result, NSData *data) {
                if (result == TILE_FAIL) standIn(result); else decode(data, q, result, give);
            }];
        });
    }
}

- (void)storeFrom:(CLLocationCoordinate2D)a to:(CLLocationCoordinate2D)b ends:(double)ends
         progress:(void (^)(int, int, int, BOOL))progress {
    [self stop];
    if (!_key[0] || !_key[1]) { [self refresh]; progress(0, 0, 0, YES); return; }
    enum { MOST = 12000 };
    _list = malloc(MOST * sizeof *_list);
    _count = 0;
    for (int c = 0; c < CH_COUNT; c++)
        _count += map_plan(c, a.latitude, a.longitude, b.latitude, b.longitude, 15, ends, _list + _count, MOST - _count);
    _next = _done = _failed = 0;
    _progress = progress;
    progress(0, _count, 0, NO);
    int job = _job;
    for (int i = 0; i < 4; i++) [self next:job];
}

- (void)next:(int)job {
    if (job != _job || _next >= _count) return;
    tile_t t = _list[_next++];
    NSString *key = _key[t.chart], *path = [self file:t key:key];
    void (^did)(BOOL) = ^(BOOL ok) {
        dispatch_async(dispatch_get_main_queue(), ^{
            if (job != self->_job) return;
            self->_done++;
            if (!ok) self->_failed++;
            BOOL end = self->_done >= self->_count;
            void (^p)(int, int, int, BOOL) = self->_progress;
            int n = self->_done, all = self->_count, bad = self->_failed;
            if (end) [self stop]; else [self next:job];
            if (p) p(n, all, bad, end);
        });
    };
    dispatch_async(_work, ^{
        if ([NSFileManager.defaultManager fileExistsAtPath:path]) { did(YES); return; }
        [self fetch:t key:key then:^(int result, NSData *data) {
            did(result != TILE_FAIL && (!data || [NSFileManager.defaultManager fileExistsAtPath:path]));
        }];
    });
}

- (void)stop {
    _job++;
    free(_list);
    _list = NULL;
    _count = _next = 0;
    _progress = nil;
}

- (void)erase {
    [self stop];
    for (int i = 0; i < CH_COUNT; i++) {
        [NSFileManager.defaultManager removeItemAtPath:[_root stringByAppendingPathComponent:kChartName[i]] error:nil];
        _old[i] = nil;
        [NSUserDefaults.standardUserDefaults removeObjectForKey:[NSString stringWithFormat:@"efis.chart.old.%d", i]];
        if (_key[i]) [NSFileManager.defaultManager createDirectoryAtPath:[self folder:i key:_key[i]] withIntermediateDirectories:YES attributes:nil error:nil];
    }
    map_forget();
}
@end

#pragma mark - Instrument view

@interface EfisController : UIViewController <CLLocationManagerDelegate, UIGestureRecognizerDelegate>
- (void)refreshCharts;
@end

@implementation EfisController {
    CMMotionManager *_motion;
    CMAltimeter *_altimeter;
    CLLocationManager *_location;
    CADisplayLink *_link;
    UISelectionFeedbackGenerator *_tick;
    UIImpactFeedbackGenerator *_thud;
    uint32_t *_px;
    CGContextRef _ctx;
    int _w, _h;
    double _acc[3];
    BOOL _haveAcc, _warned, _newCharts;
    ChartStore *_charts;
    UIPinchGestureRecognizer *_pinch;
    UITouch *_finger;                       // the one finger the instruments follow
}

- (void)viewDidLoad {
    [super viewDidLoad];
    self.view.backgroundColor = UIColor.blackColor;
    self.view.multipleTouchEnabled = YES;       // two fingers zoom the map
    _pinch = [[UIPinchGestureRecognizer alloc] initWithTarget:self action:@selector(pinch:)];
    _pinch.delegate = self;
    _pinch.delaysTouchesEnded = NO;
    [self.view addGestureRecognizer:_pinch];
    self.view.layer.contentsGravity = kCAGravityResize;
    _tick = [UISelectionFeedbackGenerator new];
    _thud = [[UIImpactFeedbackGenerator alloc] initWithStyle:UIImpactFeedbackStyleMedium];
    UIDevice.currentDevice.batteryMonitoringEnabled = YES;
    [self startMotion];
    [self startLocation];
    _charts = [ChartStore new];
    __weak EfisController *me = self;
    _charts.changed = ^{ EfisController *s = me; if (s) s->_newCharts = YES; };
    _link = [CADisplayLink displayLinkWithTarget:self selector:@selector(frame:)];
    _link.preferredFramesPerSecond = 30;
    [_link addToRunLoop:NSRunLoop.mainRunLoop forMode:NSRunLoopCommonModes];
}

- (BOOL)prefersStatusBarHidden { return YES; }
- (BOOL)prefersHomeIndicatorAutoHidden { return YES; }
- (UIRectEdge)preferredScreenEdgesDeferringSystemGestures { return UIRectEdgeAll; }
- (UIInterfaceOrientationMask)supportedInterfaceOrientations { return UIInterfaceOrientationMaskPortrait; }

- (void)viewDidLayoutSubviews {
    [super viewDidLayoutSubviews];
    CGFloat k = MIN(self.traitCollection.displayScale, 3);
    if (k < 1) k = 2;
    int w = (int)lround(self.view.bounds.size.width * k), h = (int)lround(self.view.bounds.size.height * k);
    if (w < 100 || h < 100) return;
    if (w != _w || h != _h) {
        if (_ctx) CGContextRelease(_ctx);
        free(_px);
        _px = calloc((size_t)w * (size_t)h, 4);
        CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        _ctx = CGBitmapContextCreate(_px, (size_t)w, (size_t)h, 8, (size_t)w * 4, cs,
                                     (uint32_t)kCGImageAlphaNoneSkipFirst | (uint32_t)kCGBitmapByteOrder32Little);
        CGColorSpaceRelease(cs);
        _w = w;
        _h = h;
    }
    UIEdgeInsets s = self.view.safeAreaInsets;
    efis_layout(w, h, (float)(s.top * k), (float)(s.bottom * k));
}

- (void)viewDidAppear:(BOOL)animated {
    [super viewDidAppear:animated];
    if (_warned) return;
    _warned = YES;
    [self say:@"Experimental" text:@"Not a certified instrument. Never use it as a primary, backup or sole reference for attitude or navigation."];
}

- (void)say:(NSString *)title text:(NSString *)text {
    UIAlertController *a = [UIAlertController alertControllerWithTitle:title message:text preferredStyle:UIAlertControllerStyleAlert];
    [a addAction:[UIAlertAction actionWithTitle:@"OK" style:UIAlertActionStyleDefault handler:nil]];
    [self presentViewController:a animated:YES completion:nil];
}

#pragma mark sensors

- (void)startMotion {
    _motion = [CMMotionManager new];
    _motion.accelerometerUpdateInterval = 0.01;
    _motion.gyroUpdateInterval = 0.01;
    __weak EfisController *me = self;
    [_motion startAccelerometerUpdatesToQueue:NSOperationQueue.mainQueue withHandler:^(CMAccelerometerData *d, NSError *e) {
        EfisController *s = me;
        if (!d || !s) return;
        // iOS reports the opposite sign to a real accelerometer: at rest it points down.
        s->_acc[0] = -9.80665 * d.acceleration.x;
        s->_acc[1] = -9.80665 * d.acceleration.y;
        s->_acc[2] = -9.80665 * d.acceleration.z;
        s->_haveAcc = YES;
    }];
    [_motion startGyroUpdatesToQueue:NSOperationQueue.mainQueue withHandler:^(CMGyroData *d, NSError *e) {
        EfisController *s = me;
        if (!d || !s || !s->_haveAcc) return;
        double w[3] = { d.rotationRate.x, d.rotationRate.y, d.rotationRate.z };
        efis_imu(d.timestamp, s->_acc, w);
    }];
    // Core Motion removes the phone's own magnetism; the core does the levelling.
    if (_motion.deviceMotionAvailable && _motion.magnetometerAvailable) {
        _motion.deviceMotionUpdateInterval = 0.04;
        _motion.showsDeviceMovementDisplay = YES;       // iOS asks for the calibration movement if needed
        [_motion startDeviceMotionUpdatesUsingReferenceFrame:CMAttitudeReferenceFrameXArbitraryCorrectedZVertical
                                                     toQueue:NSOperationQueue.mainQueue
                                                 withHandler:^(CMDeviceMotion *d, NSError *e) {
            if (!d) return;
            CMCalibratedMagneticField m = d.magneticField;
            double b[3] = { m.field.x, m.field.y, m.field.z };
            efis_mag(d.timestamp, b, (int)m.accuracy);
        }];
    }
    if ([CMAltimeter isRelativeAltitudeAvailable]) {
        _altimeter = [CMAltimeter new];
        [_altimeter startRelativeAltitudeUpdatesToQueue:NSOperationQueue.mainQueue withHandler:^(CMAltitudeData *d, NSError *e) {
            if (d) efis_baro(d.timestamp, d.relativeAltitude.doubleValue);
        }];
    }
}

- (void)startLocation {
    _location = [CLLocationManager new];
    _location.delegate = self;
    _location.desiredAccuracy = kCLLocationAccuracyBestForNavigation;
    _location.distanceFilter = kCLDistanceFilterNone;
    _location.activityType = CLActivityTypeAirborne;
    [_location requestWhenInUseAuthorization];
    [_location startUpdatingLocation];
}

- (void)locationManagerDidChangeAuthorization:(CLLocationManager *)m {
    if (m.authorizationStatus == kCLAuthorizationStatusDenied)
        [self say:@"Location is off" text:@"Turn on precise location for this app in Settings. Without GPS the attitude is not protected from acceleration."];
    else [m startUpdatingLocation];
}

- (void)locationManager:(CLLocationManager *)m didUpdateLocations:(NSArray<CLLocation *> *)list {
    for (CLLocation *l in list) {
        double age = -l.timestamp.timeIntervalSinceNow, now = CACurrentMediaTime();
        if (l.horizontalAccuracy < 0 || l.horizontalAccuracy > 100 || age > 3) continue;
        efis_gps(now - MAX(age, 0), now, l.coordinate.latitude, l.coordinate.longitude, l.speed, l.course,
                 l.altitude, l.speedAccuracy);
    }
}

- (void)locationManager:(CLLocationManager *)m didFailWithError:(NSError *)e { }

#pragma mark frame

- (void)frame:(CADisplayLink *)link {
    if (!_ctx) return;
    efis_set_brightness_shown((float)self.view.window.windowScene.screen.brightness);
    UIDevice *dev = UIDevice.currentDevice;
    efis_battery(dev.batteryLevel, dev.batteryState == UIDeviceBatteryStateCharging || dev.batteryState == UIDeviceBatteryStateFull);
    efis_render(_px, CACurrentMediaTime());
    if (efis_settings()->map) [_charts pump];
    if (_newCharts && _warned && !self.presentedViewController) {
        _newCharts = NO;
        [self say:@"New charts" text:@"The FAA has posted new charts. Those already stored are now the old edition. Store your flight's charts again before flying without a signal."];
    }
    CGImageRef img = CGBitmapContextCreateImage(_ctx);
    [CATransaction begin];
    [CATransaction setDisableActions:YES];
    self.view.layer.contents = (__bridge id)img;
    [CATransaction commit];
    CGImageRelease(img);

    int ev = efis_events();
    if (!ev) return;
    BOOL haptic = efis_settings()->haptic;
    if ((ev & EV_TICK) && haptic) { [_tick selectionChanged]; [_tick prepare]; }
    if ((ev & EV_THUD) && haptic) [_thud impactOccurred];
    if (ev & EV_BRIGHT) {
        UIScreen *sc = self.view.window.windowScene.screen;
        sc.brightness = MAX(0.05, MIN(1.0, sc.brightness + efis_bright_delta()));
    }
    if (ev & EV_SAVE) saveSettings();
    if (self.presentedViewController) return;
    if (ev & EV_MENU) [self menu];
    if (ev & EV_DIRECT) [self direct];
}

- (BOOL)gestureRecognizerShouldBegin:(UIGestureRecognizer *)r { return r != _pinch || efis_settings()->map; }

- (void)pinch:(UIPinchGestureRecognizer *)p {
    if (p.state == UIGestureRecognizerStateChanged) {
        CGPoint c = [p locationInView:self.view];
        CGFloat k = self.view.bounds.size.width > 0 ? _w / self.view.bounds.size.width : 1;
        efis_pinch((float)p.scale, (float)(c.x * k), (float)(c.y * k));
    }
    p.scale = 1;
}

- (void)touch:(NSSet<UITouch *> *)touches phase:(int)phase {
    if (phase == TOUCH_DOWN && !_finger) _finger = touches.anyObject;
    UITouch *t = _finger;
    if (!t || ![touches containsObject:t]) return;
    if (phase == TOUCH_UP || phase == TOUCH_CANCEL) _finger = nil;
    CGPoint p = [t locationInView:self.view];
    CGFloat k = self.view.bounds.size.width > 0 ? _w / self.view.bounds.size.width : 1;
    efis_touch(phase, (float)(p.x * k), (float)(p.y * k), CACurrentMediaTime());
}
- (void)touchesBegan:(NSSet<UITouch *> *)t withEvent:(UIEvent *)e { [self touch:t phase:TOUCH_DOWN]; }
- (void)touchesMoved:(NSSet<UITouch *> *)t withEvent:(UIEvent *)e { [self touch:t phase:TOUCH_MOVE]; }
- (void)touchesEnded:(NSSet<UITouch *> *)t withEvent:(UIEvent *)e { [self touch:t phase:TOUCH_UP]; }
- (void)touchesCancelled:(NSSet<UITouch *> *)t withEvent:(UIEvent *)e { [self touch:t phase:TOUCH_CANCEL]; }

#pragma mark menus

- (void)direct {
    DirectController *d = [[DirectController alloc] initWithStyle:UITableViewStylePlain];
    UINavigationController *n = [[UINavigationController alloc] initWithRootViewController:d];
    n.overrideUserInterfaceStyle = UIUserInterfaceStyleDark;
    // a half-height sheet, so the attitude above it stays in view
    n.sheetPresentationController.detents = @[UISheetPresentationControllerDetent.mediumDetent,
                                              UISheetPresentationControllerDetent.largeDetent];
    n.sheetPresentationController.largestUndimmedDetentIdentifier = UISheetPresentationControllerDetentIdentifierMedium;
    [self presentViewController:n animated:YES completion:nil];
}

- (void)menu {
    settings_t *s = efis_settings();
    UIAlertController *a = [UIAlertController alertControllerWithTitle:nil message:nil preferredStyle:UIAlertControllerStyleActionSheet];
    __weak EfisController *me = self;
    void (^item)(NSString *, void (^)(void)) = ^(NSString *title, void (^run)(void)) {
        [a addAction:[UIAlertAction actionWithTitle:title style:UIAlertActionStyleDefault handler:^(UIAlertAction *x) {
            run();
            saveSettings();
        }]];
    };
    item(s->map ? @"Show HSI" : @"Show map", ^{ efis_set_page(!s->map); });
    item(@"Offline charts\u2026", ^{ [me offline]; });
    if (!efis_moving()) {
        item(@"Set level", ^{ [me setLevel]; });
        item(@"Realign (hold still)", ^{ efis_realign(); });
    }
    item([NSString stringWithFormat:@"Pitch trim (%+.2f\u00b0)", s->pitch_trim], ^{ [me trim]; });
    item([NSString stringWithFormat:@"Compass offset (%+.0f\u00b0)", s->hdg_offset], ^{ [me compass]; });
    item(s->true_north ? @"Directions: true" : @"Directions: magnetic", ^{ s->true_north = !s->true_north; });
    item(@[@"Speed: knots", @"Speed: mph", @"Speed: km/h"][(NSUInteger)(s->unit % 3)], ^{ s->unit = (s->unit + 1) % 3; });
    item(s->haptic ? @"Haptics: on" : @"Haptics: off", ^{ s->haptic = !s->haptic; });
    item(@"Diagnostics", ^{ efis_toggle_diag(); });
    [a addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    a.overrideUserInterfaceStyle = UIUserInterfaceStyleDark;
    a.popoverPresentationController.sourceView = self.view;
    a.popoverPresentationController.sourceRect = CGRectMake(40, 80, 1, 1);
    [self presentViewController:a animated:YES completion:nil];
}

- (void)refreshCharts { [_charts refresh]; }

- (void)offline {
    UIAlertController *a = [UIAlertController alertControllerWithTitle:@"Offline charts"
        message:@"Charts you have looked at are kept. You can also store the charts for a flight before you go." preferredStyle:UIAlertControllerStyleAlert];
    __weak EfisController *me = self;
    ChartStore *charts = _charts;
    [a addAction:[UIAlertAction actionWithTitle:@"Store charts for this flight" style:UIAlertActionStyleDefault handler:^(UIAlertAction *x) { [me store]; }]];
    [a addAction:[UIAlertAction actionWithTitle:@"Delete stored charts" style:UIAlertActionStyleDestructive handler:^(UIAlertAction *x) { [charts erase]; }]];
    [a addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:a animated:YES completion:nil];
}

- (void)store {
    double la, lo;
    const nav_t *n = efis_nav();
    BOOL pos = efis_position(&la, &lo);
    if (!pos && !n->has_dest) { [self say:@"Not yet" text:@"Needs a GPS position or a Direct-To waypoint first."]; return; }
    CLLocationCoordinate2D a = { la, lo }, b = a;
    if (n->has_dest) b = (CLLocationCoordinate2D){ n->dest.lat, n->dest.lon };
    if (!pos) a = b;
    NSString *what = n->has_dest && pos ? [NSString stringWithFormat:@"From here to %s: 15 NM each side, 30 NM around both ends", n->dest.ident]
                                        : @"50 NM around this position";
    UIAlertController *c = [UIAlertController alertControllerWithTitle:@"Storing charts" message:what preferredStyle:UIAlertControllerStyleAlert];
    __weak UIAlertController *box = c;
    __weak EfisController *me = self;
    ChartStore *charts = _charts;
    [c addAction:[UIAlertAction actionWithTitle:@"Stop" style:UIAlertActionStyleCancel handler:^(UIAlertAction *x) { [charts stop]; }]];
    [self presentViewController:c animated:YES completion:^{
        [charts storeFrom:a to:b ends:n->has_dest && pos ? 30 : 50 progress:^(int done, int total, int failed, BOOL finished) {
            if (!finished) {
                box.message = [NSString stringWithFormat:@"%@\n\nSectional and IFR low: %d of %d%@", what, done, total,
                               failed ? [NSString stringWithFormat:@", %d failed", failed] : @""];
                return;
            }
            [box dismissViewControllerAnimated:YES completion:^{
                if (!total) [me say:@"Not stored" text:@"The FAA chart service could not be reached. Connect to the internet and try again."];
                else if (failed) [me say:@"Not complete" text:[NSString stringWithFormat:@"%d of %d chart squares failed. Try again; those already stored are kept.", failed, total]];
                else [me say:@"Charts stored" text:[NSString stringWithFormat:@"%@.\n\nSectional and IFR low will show without a signal. The closest zoom is a little softer unless you have looked at it while connected.", what]];
            }];
        }];
    }];
}

- (void)trim {
    settings_t *s = efis_settings();
    UIAlertController *a = [UIAlertController alertControllerWithTitle:@"Pitch trim"
        message:[NSString stringWithFormat:@"%+.2f\u00b0", s->pitch_trim] preferredStyle:UIAlertControllerStyleAlert];
    __weak EfisController *me = self;
    for (NSNumber *step in @[@0.25, @-0.25]) {
        [a addAction:[UIAlertAction actionWithTitle:step.doubleValue > 0 ? @"Up 0.25\u00b0" : @"Down 0.25\u00b0"
                                              style:UIAlertActionStyleDefault handler:^(UIAlertAction *x) {
            s->pitch_trim = MAX(-5, MIN(5, s->pitch_trim + step.doubleValue));
            saveSettings();
            [me trim];
        }]];
    }
    [a addAction:[UIAlertAction actionWithTitle:@"Done" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:a animated:YES completion:nil];
}

- (void)compass {
    settings_t *s = efis_settings();
    UIAlertController *a = [UIAlertController alertControllerWithTitle:@"Compass offset"
        message:[NSString stringWithFormat:@"%+.0f\u00b0\n\nCompare with a known magnetic heading, engine and avionics running. Match GPS track only while taxiing straight.", s->hdg_offset]
        preferredStyle:UIAlertControllerStyleAlert];
    __weak EfisController *me = self;
    for (NSNumber *step in @[@1.0, @-1.0]) {
        [a addAction:[UIAlertAction actionWithTitle:step.doubleValue > 0 ? @"+1\u00b0" : @"\u22121\u00b0"
                                              style:UIAlertActionStyleDefault handler:^(UIAlertAction *x) {
            s->hdg_offset = MAX(-45, MIN(45, s->hdg_offset + step.doubleValue));
            saveSettings();
            [me compass];
        }]];
    }
    [a addAction:[UIAlertAction actionWithTitle:@"Match GPS track now" style:UIAlertActionStyleDefault handler:^(UIAlertAction *x) {
        if (efis_compass_match()) { saveSettings(); [me compass]; }
        else [me say:@"Not matched" text:@"Needs a working compass within 45\u00b0 of a steady GPS track, moving straight."];
    }]];
    [a addAction:[UIAlertAction actionWithTitle:@"Done" style:UIAlertActionStyleCancel handler:nil]];
    [self presentViewController:a animated:YES completion:nil];
}

- (void)setLevel {
    UIAlertController *a = [UIAlertController alertControllerWithTitle:@"Set level"
        message:@"Phone in its mount, aircraft in level-flight attitude, engine off. After you tap Start, keep still for 3 seconds."
        preferredStyle:UIAlertControllerStyleAlert];
    __weak EfisController *me = self;
    [a addAction:[UIAlertAction actionWithTitle:@"Cancel" style:UIAlertActionStyleCancel handler:nil]];
    [a addAction:[UIAlertAction actionWithTitle:@"Start" style:UIAlertActionStyleDefault handler:^(UIAlertAction *x) {
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 3 * (int64_t)NSEC_PER_SEC), dispatch_get_main_queue(), ^{
            int r = efis_level();
            NSString *t = @[@"Level saved. Set it again whenever the phone or its mount is moved.",
                            @"It was moving. Try again with everything still.",
                            @"The phone is lying too flat. Mount it upright, facing you.",
                            @"No motion data from this phone."][(NSUInteger)r];
            [me say:r ? @"Not set" : @"Done" text:t];
        });
    }]];
    [self presentViewController:a animated:YES completion:nil];
}
@end

#pragma mark - App

@interface SceneDelegate : UIResponder <UIWindowSceneDelegate>
@property (nonatomic, strong) UIWindow *window;
@end
@implementation SceneDelegate
- (void)scene:(UIScene *)scene willConnectToSession:(UISceneSession *)session options:(UISceneConnectionOptions *)options {
    if (![scene isKindOfClass:UIWindowScene.class]) return;
    self.window = [[UIWindow alloc] initWithWindowScene:(UIWindowScene *)scene];
    self.window.rootViewController = [EfisController new];
    [self.window makeKeyAndVisible];
    UIApplication.sharedApplication.idleTimerDisabled = YES;
}
- (void)sceneDidBecomeActive:(UIScene *)scene {
    UIApplication.sharedApplication.idleTimerDisabled = YES;
    [(EfisController *)self.window.rootViewController refreshCharts];
}
- (void)sceneWillResignActive:(UIScene *)scene { saveSettings(); }
@end

@interface AppDelegate : UIResponder <UIApplicationDelegate>
@end
@implementation AppDelegate {
    NSData *_nav;       // the core points into this; keep it for the life of the app
}
- (BOOL)application:(UIApplication *)app didFinishLaunchingWithOptions:(NSDictionary *)o {
    _nav = [NSData dataWithContentsOfFile:[NSBundle.mainBundle pathForResource:@"navdata" ofType:@"bin"]];
    db_load(_nav.bytes, (long)_nav.length);
    NSData *d = [NSUserDefaults.standardUserDefaults dataForKey:kSettings];
    settings_t s;
    memset(&s, 0, sizeof s);
    BOOL ok = d.length == sizeof s || d.length == SETTINGS_OLD;      // saved before the map was added
    if (ok) memcpy(&s, d.bytes, d.length);
    efis_init(ok ? &s : NULL);
    return YES;
}
@end

int main(int argc, char *argv[]) {
    @autoreleasepool {
        return UIApplicationMain(argc, argv, nil, NSStringFromClass(AppDelegate.class));
    }
}
