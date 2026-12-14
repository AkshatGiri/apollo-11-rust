// Optional test fixture recorder for the external yaAGC C API. See README.md.
// No flight equations or Rust code are linked here. Addresses are octal,
// with erasable banks flattened (e.g. E7,1642 is 03642).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "yaAGC.h"
#include "agc_engine.h"

static agc_t cpu;
static const char *image;
#define M(addr) cpu.Erasable[(addr) >> 8][(addr) & 0377]
#define DP 268435456.0
#define RADIUS 1737400.0

// No debugger or external devices.
int DebugMode;
void BacktraceAdd(agc_t *state, int cause) { (void)state; (void)cause; }

static int word(int n) { return n < 0 ? 077777 + n : n; }
static int value(int n) { return n > 037777 ? n - 077777 : n; }

static void put(int addr, double n, double scale) {
    long bits = lround(n * DP / scale);
    if (labs(bits) >= DP) abort();
    M(addr) = word(bits / 16384);
    M(addr + 1) = word(bits % 16384);
}

static double read_dp(int addr, double scale) {
    return (value(M(addr)) * 16384.0 + value(M(addr + 1))) * scale / DP;
}

static void vector(int addr, double x, double y, double z, double scale) {
    put(addr, x, scale);
    put(addr + 2, y, scale);
    put(addr + 4, z, scale);
}

static void print_vector(int addr, double scale) {
    printf(" %.9f %.9f %.9f", read_dp(addr, scale),
           read_dp(addr + 2, scale), read_dp(addr + 4, scale));
}

// A negative stop runs ?GUIDSUB through the DDUMCALC decision. Return
// zero when the AGC requests another unpowered navigation solution.
static int run_until(int ebank, int bank, int start, int end_bank, int stop) {
    M(RegEB) = ebank << 8;
    M(RegFB) = bank << 10;
    M(RegBB) = (bank << 10) | ebank;
    M(RegZ) = start;
    int in_ddum = 0;
    for (int i = 0; i < 200000; ++i) {
        if (M(RegFB) == (032 << 10) && M(RegZ) == 03102) in_ddum = 1;
        if (in_ddum && !cpu.PendFlag) {
            // Interpreter dispatch with LOC at the reintegration branch.
            if (M(RegZ) == 06061 && M(0164) == 03147) return 0;
            if (M(RegFB) == (032 << 10) && M(RegZ) == 03202) return 1; // IGNALGRT
        }
        // Executive allocations can also reach WHIMPER through BAILOUT1.
        if ((stop == 05160 || stop == 05215) && M(RegZ) == 05644 && !cpu.PendFlag) return 0;
        if (M(RegFB) == (end_bank << 10) && M(RegZ) == stop && !cpu.PendFlag) return 1;
        agc_engine(&cpu);
    }
    fprintf(stderr, "Did not reach %02o,%04o from %02o,%04o (now at %02o,%04o)\n",
            end_bank, stop, bank, start, M(RegFB) >> 10, M(RegZ));
    exit(1);
}

static int run_bank(int ebank, int bank, int start, int stop) {
    return run_until(ebank,bank,start,bank,stop);
}

static int run(int bank, int start, int stop) {
    return run_bank(7,bank,start,stop);
}

static void init(double mass) {
    memset(&cpu, 0, sizeof cpu);
    if (agc_engine_init(&cpu, image, NULL, 0)) exit(1);
    InhibitAlarms = 1;
    cpu.AllowInterrupt = 0;
    cpu.InIsr = 1;
    M(0120) = M(0166) = 0401; // FIXLOC, PUSHLOC -> VAC1

    // G prelaunch load, pp. 4–8. RBRFG through TAUVERT.
    static const int pad[] = {
        0,01506,0,0,077774,072222,077772,072612,0,0,077777,076300,
        04,037445,0,0,077667,050111,077777,074261,077113,060670,077472,072437,
        037777,037777,00567,025762,
        0,01036,0,0,077777,077574,077777,070152,0,0,0,00306,
        077775,074720,0,0,077773,075055,0,00676,077747,056422,00022,035646,
        0,0,00567,04704,00416,016071,077731,044630,077125,062404,
        076607,061356,072634,051602,072775,057777,04114,04454,
        077777,073242,0,0,0,0,01750,0
    };
    for (size_t i = 0; i < sizeof pad / sizeof *pad; ++i) M(02402 + i) = pad[i];
    M(03422) = 05050; M(03423) = 01407; M(03424) = 00226;
    M(03425) = 075240; M(03426) = 077743; // ZOOMTIME through LEADTIME

    vector(02602, 1,0,0, 2); vector(02610, 0,1,0, 2); vector(02616, 0,0,1, 2); // CG
    vector(02145, 1,0,0, 2); vector(02153, 0,1,0, 2); // XNBPIP, YNBPIP
    vector(03634, RADIUS,0,0, 16777216); put(02332, RADIUS, 16777216);
    vector(01236, -1.62,0,0, 12800); // GDT/2
    put(01244, mass, 65536);
}

static void pass(const char *label, int phase, double t, double x, double y, double z,
                 double vx, double vy, double vz, double mass, int clicks) {
    init(mass);
    M(01351) = word(phase); M(03647) = word(-2); M(01011) = 63 + phase;
    x += RADIUS;
    double r = sqrt(x*x + y*y + z*z);
    vector(03520, x,y,z, 16777216); vector(03526, vx,vy,vz, 12800);
    vector(03536, x/r,y/r,z/r, 2); // UNIT/R/
    put(03642, -t, 1310.72);
    if (phase == -1) {
        double k = -4.902778e12 / (r*r*r);
        vector(01236, x*k,y*k,z*k, 12800);
        M(01011) = 63; M(03646) = 40; M(03647) = 0;
        put(03624, 100000, DP); put(03560, 100000-t*100, DP);
        put(03642, 0, 1310.72);
        vector(0401+20, vx,vy,vz, 3200); // VATT1
        vector(01733, 1,0,0, 2); vector(01741, 0,1,0, 2); vector(01747, 0,0,1, 2);
        run(031, 02455, -1); // ?GUIDSUB+1 to DDUMCALC
        printf("%s %.2f", label, read_dp(0441, DP)/100 - 1000 + t);
        print_vector(03253, 12800);
        printf(" %.9f\n", read_dp(02614, 2));
        return;
    }
    if (clicks) {
        M(0102) = 040; M(03666) = 99; M(01267) = 143; M(01266) = 572;
    }
    run(031, clicks ? 02704 : 03013, 03432); // REDESIG or RGVGCALC to STEER?
    // Inputs, TTF, /AFC/, UNFC, CG.y.z, scheduled program, UNWC, LAND.
    printf("%s %d %g %g %g %g %g %g %g %g", label, 63+phase, t, x-RADIUS, y, z, vx, vy, vz, mass);
    printf(" %.9f %.9f", -read_dp(03642, 1310.72), read_dp(03463, 625));
    print_vector(03253, 625);
    printf(" %.9f %d", read_dp(02614, 2), 63+M(01351));
    print_vector(03261, 2);
    print_vector(03634, 16777216);
    printf("\n");
}

static void rotating_pass(void) {
    init(8000);
    M(01351) = 1; M(01011) = 64;
    vector(02610, 0,0.8,0.6, 2); vector(02616, 0,-0.6,0.8, 2);
    vector(02324, 0,-2.661699489e-6,0, 100.0/131072); // WM
    vector(03520, RADIUS+2000,4200,-5600, 16777216);
    vector(03526, -35,-93,128.625, 12800);
    put(03624, 200, DP); put(03573, 0, DP); put(03552, -152, 1310.72);
    run(031, 02641, 03432); // TTFINCR to STEER?
    printf("rotation");
    print_vector(03634, 16777216);
    printf(" %.9f %.9f", -read_dp(03642, 1310.72), read_dp(03463, 625));
    print_vector(03253, 625);
    printf("\n");
}

static void load_rate_parameters(void) {
    M(02537) = 014370; M(02540) = 011300; M(02542) = 015164; M(02543) = 01420;
    M(02544) = 1; M(02545) = 027631; M(02546) = 013; M(02547) = 06551;
}

static void rate_constants(void) {
    load_rate_parameters();
    M(01011) = 66;
    M(03756) = M(02537); // STRTP66A copies RODSCALE into RODSCAL1
}

static void rate(int clicks, int pipa) {
    init(7400);
    rate_constants();
    vector(03520, RADIUS+30,0,0, 16777216);
    vector(03526, -2,0,0, 12800);
    put(03644, -2, 12800); M(03746) = word(clicks);
    M(037) = pipa; M(025) = 100;
    run(032, 03275, 03511); // RODCOMP to ITRPNT2+1
    printf("rate %d %d %.9f %.9f\n", clicks, pipa, read_dp(03473, 12800), read_dp(03463, 625));
}

static void throttle(double request, double measured, int previous) {
    init(8000);
    M(01011) = 63;
    put(03463, request/8000, 625); put(0, measured/8000, 625);
    M(03620) = previous;
    M(025) = 500; M(03617) = 100; M(01235) = 460;
    run(031, 02221, 02367); // THROTTLE+3 to THDUMP
    printf("throttle %.0f %.0f %d %.3f %d\n",
           request, measured, value(M(03614)), read_dp(03610, 16384), M(03617));
}

// Exercise the assembled guidance loop over consecutive navigation samples.

static void input_vector(int address, double scale) {
    double x, y, z;
    if (scanf("%lf%lf%lf", &x, &y, &z) != 3) exit(2);
    vector(address, x, y, z, scale);
}

static void output_vector(int address, double scale) {
    for (int i = 0; i < 6; i += 2)
        printf(" %.12f", read_dp(address+i, scale));
}

// The live demo starts with a sequence of coast samples. Check that
// DDUMCALC requests each epoch independently, including the final stop.
// As in the isolated ignition case, landing is at 100,000 centiseconds.
static int demo_ignition(void) {
    int count;
    double mass;
    if (scanf("%d%lf", &count, &mass) != 2 || count < 1 || count > 40) exit(2);
    init(mass);
    input_vector(03634, 16777216); // LAND at the nominal landing epoch
    input_vector(02324, 100.0/131072); // WM
    M(01351) = word(-1); M(01011) = 63; M(03646) = 40;
    put(03624, 100000, DP);
    vector(01733, 1,0,0, 2); vector(01741, 0,1,0, 2); vector(01747, 0,0,1, 2);
    int epoch = 100000 - 66440; // TLAND - GUIDDURN
    for (int i = 0; i < count; ++i) {
        int cs;
        if (scanf("%d", &cs) != 1) exit(2);
        if (epoch != cs + 100000) {
            fprintf(stderr, "Coast epoch differs at iteration %d, AGC %d vs Rust %d cs\n",
                    i + 1, epoch - 100000, cs);
            exit(1);
        }
        put(03560, epoch, DP);
        input_vector(03520, 16777216); // R
        input_vector(0401+20, 3200); // VATT1
        input_vector(01236, 12800); // GDT/2
        M(0120) = M(0166) = 0401;
        M(0121) = 0;
        int accepted = run(031, 02455, -1);
        if (M(0121) || accepted != (i + 1 == count)) {
            fprintf(stderr, "Ignition overflow or convergence mismatch on iteration %d\n", i+1);
            exit(1);
        }
        epoch = (int)read_dp(0441, DP); // TDEC1
    }
    printf("%.0f", read_dp(03441, DP) - 100000); // TIG, in centiseconds
    output_vector(03253, 12800); // final trim correction
    printf(" %.9f\n", read_dp(02626, 16777216)); // OUTOFPLN
    M(01351) = M(03647) = 0; // P63 powered phase, first pass
    return epoch;
}

enum replay_mode { FROZEN, DETAILED, DEMO };

static void replay(FILE *sites, enum replay_mode mode) {
    int origin = 0;
    if (mode == DEMO) {
        // Keep the AGC's own LAND, CG, TPIP and TTF/8 from ignition.
        origin = demo_ignition();
    } else {
        int phase;
        double estimate;
        if (scanf("%d%lf", &phase, &estimate) != 2) exit(2);
        init(15000);
        M(01351) = phase;
        M(01011) = 63 + phase;
        put(03642, -estimate, 1310.72);
        input_vector(03634, 16777216); // LAND
        input_vector(02324, 100.0/131072); // WM
        for (int row = 0; row < 3; ++row) input_vector(02602 + row*6, 2); // CG
    }
    // Reserve VAC1 and permit NEWMODEX to queue both display jobs without
    // preempting the test. No scheduler or external interrupt service runs.
    M(0167) = 035401;
    for (int i = 1; i < 8; ++i) M(0167 + 12*i) = 077777;

    int cs;
    double mass;
    while (scanf("%d%lf", &cs, &mass) == 2) {
        if (sites) { // diagnostic run only
            double x, y, z;
            if (fscanf(sites, "%lf%lf%lf", &x, &y, &z) != 3) exit(2);
            vector(03634, x, y, z, 16777216);
        }
        put(03560, origin + cs, DP); // PIPTIME1
        put(01244, mass, 65536);
        input_vector(03520, 16777216); // R
        input_vector(03526, 12800); // V
        input_vector(01236, 12800); // GDT/2
        input_vector(02145, 2); // XNBPIP
        input_vector(02153, 2); // YNBPIP
        double x = read_dp(03520, 16777216), y = read_dp(03522, 16777216);
        double z = read_dp(03524, 16777216), r = sqrt(x*x + y*y + z*z);
        vector(03536, x/r, y/r, z/r, 2); // UNIT/R/

        M(0120) = M(0166) = 0401; // new interpreter work area
        M(0121) = 0; // OVFIND
        run(031, 02601, 03432); // GUILDRET to STEER?, including phase starts
        if (M(0121)) {
            fprintf(stderr, "AGC overflow at %d cs\n", cs);
            exit(1);
        }
        printf("%d %d %d %.9f %.9f", cs, M(01011), 63 + M(01351),
               -read_dp(03642,1310.72), read_dp(03463,625));
        output_vector(03253, 625); // UNFC/2
        output_vector(03634, 16777216);
        output_vector(03261, 2); // UNWC/2
        if (mode != FROZEN) {
            // TREDES, RANGEDSP, VHORIZ and the next guidance frame.
            printf("\t%d %.12f %.12f", value(M(03666)), read_dp(02624, 16777216),
                   read_dp(02262, 12800));
            output_vector(02602, 2); // CG X
            output_vector(02616, 2); // CG Z
            printf(" %d %.0f",value(M(03667)),read_dp(03475,DP)); // LOOKANGL, TTFDISP
        }
        putchar('\n');
    }
    if (!feof(stdin)) exit(2);
}

#include "systems.h"
#include "flight.h"

int main(int argc, char **argv) {
    if (argc < 2) return 1;
    image = argv[1];
    if ((argc == 3 || argc == 4) && !strcmp(argv[2], "--replay")) {
        FILE *sites = NULL;
        if (argc == 4 && !(sites = fopen(argv[3], "r"))) return 1;
        replay(sites, FROZEN);
        if (sites) fclose(sites);
        return 0;
    }
    if (argc == 3 && !strcmp(argv[2], "--detailed")) {
        replay(NULL, DETAILED);
        return 0;
    }
    if (argc == 3 && !strcmp(argv[2], "--demo")) {
        replay(NULL, DEMO);
        return 0;
    }
    if (argc == 3 && !strcmp(argv[2], "--flight")) {
        flight();
        return 0;
    }
    if (argc == 3 && !strcmp(argv[2], "--trig")) {
        trigonometry();
        return 0;
    }
    if (argc == 3 && !strcmp(argv[2], "--systems")) {
        systems();
        return 0;
    }
    if (argc != 2) return 1;
    pass("quadratic", 0,500,-39782,100,-436655,420,1,1635,15000,0);
    pass("quadratic", 0,160,7000,130,-33500,-77,1.5,385,9500,0);
    pass("quadratic", 0,63,2200,50,-8350,-43,-1,175,8400,0);
    pass("quadratic", 1,150,2000,20,-7000,-35,1,155,8000,0);
    pass("quadratic", 1,95,800,30,-2000,-21,-1,58,7800,0);
    pass("quadratic", 1,38,120,-2,-120,-5,0,6,7400,0);
    pass("quadratic", 1,12,50,0,-18,-2,0,2,7400,0);
    pass("vertical", 2,10,30,2,-8,-1,-0.1,0.2,7400,0);
    pass("last_braking", 0,65,2200,0,-8350,-43,0,175,8400,0);
    pass("first_approach", 1,168.32,2110,0,-8000,-42,0,168,8400,0);
    pass("redesignate", 1,150,2000,0,-7000,-35,0,155,8000,1);
    pass("ignition", -1,664.4,-39782,100,-436655,420,1,1646.5,15000,0);
    rotating_pass();
    rate(1,162); rate(0,130); rate(2,180); rate(-12,162); rate(12,162);
    throttle(20000,25000,1800); throttle(39000,25000,1595);
    throttle(28000,43500,3467); throttle(25000,43500,3471);
}
