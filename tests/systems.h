// Additional breakpoints for tests/reference.c. Rows carry raw instrument
// readings. Print the stored registers in integer ticks to avoid tolerances.

// Three angles per call. CDUTRIGS uses X,Y,Z order for its inputs and
// Y,Z,X order for the stored sines and cosines.
static void trigonometry(void) {
    const int offset[] = { 4,0,2 };
    for (int n=-16384; n<16384; n+=3) {
        init(7400);
        for (int i=0; i<3; ++i) M(032+i) = (n+i) & 077777;
        run(023,03547,03614);
        double precise[3][2];
        for (int i=0; i<3; ++i) {
            precise[i][0] = read_dp(0736+offset[i],DP);
            precise[i][1] = read_dp(0744+offset[i],DP);
            M(0766+offset[i]) = M(032+i);
        }
        run(023,03615,03645);
        for (int i=0; i<3 && n+i<16384; ++i)
            printf("%d %.0f %.0f %.0f %.0f\n", n+i, precise[i][0],precise[i][1],
                   read_dp(0736+offset[i],DP),read_dp(0744+offset[i],DP));
    }
}

static void gimbals(int destination) {
    for (int i=0; i<3; ++i) {
        int n;
        if (scanf("%d",&n)!=1) exit(2);
        M(destination+i) = n & 077777;
    }
}

static void controls(char mode) {
    static int old, weight[2], target[2], in_rate;
    int elapsed, delay;
    double mass;
    if (scanf("%lf%d%d", &mass, &elapsed, &delay) != 3) exit(2);
    init(mass);

    if (mode == 'R' && !in_rate) {
        old = weight[0] = weight[1] = 0; // STRTP66A
        put(03644, -2, 12800); // initial captured rate
    } else {
        M(03644) = target[0]; M(03645) = target[1];
    }
    M(03620) = old; M(03610) = weight[0]; M(03611) = weight[1];
    in_rate = mode == 'R';

    if (in_rate) {
        int clicks, age, cs, n[3], last[3];
        if (scanf("%d%d%d%d%d%d%d%d%d", &clicks, &age, &cs,
                  &n[0], &n[1], &n[2], &last[0], &last[1], &last[2]) != 9) exit(2);
        rate_constants();
        input_vector(03520, 16777216); // R
        input_vector(03526, 12800);    // V
        input_vector(01236, 12800);    // GDT/2
        input_vector(02630, 12800);    // VBIAS
        gimbals(032);
        M(03746) = word(clicks);
        M(025) = 500; M(01235) = 500 - age; M(03760) = 500 - cs;
        for (int i = 0; i < 3; ++i) {
            M(037 + i) = word(n[i]);
            M(03763 + i) = word(n[i] - last[i]);
        }
        run(032, 03275, 03511); // RODCOMP through ITRPNT2
        if (M(0121)) { fprintf(stderr, "RODCOMP overflow\n"); exit(1); }
        target[0] = M(03644); target[1] = M(03645);
        printf("%.0f %.0f %.0f %.0f ", read_dp(03644, DP), read_dp(03473, DP),
               read_dp(0154, DP), read_dp(03463, DP));
        int hi=M(0154), lo=M(0155);
        run(032,03514,03531); // VHORCOMP after THROTTLE
        printf("%.0f %.0f ",read_dp(03774,DP),read_dp(02262,DP)); // HCALC1, VHORIZ
        M(0) = SignExtend(hi); M(1) = SignExtend(lo); // DXCH MPAC
    } else {
        double request, measured;
        if (scanf("%lf%lf", &request, &measured) != 2) exit(2);
        M(01011) = 63;
        put(03463, request, 625); put(0, measured, 625);
    }

    // Set the decision clock and the sample epoch separately. One tick
    // elapses during THROTTLE on the paths exercised here.
    cpu.ScalerCounter = 0;
    cpu.InputChannel[ChanSCALER1] = 0;
    M(025) = 1000; M(03617) = 1000 - elapsed;
    M(01235) = M(03762) = 1001 - delay;
    run(031, 02221, 02367); // THROTTLE+3 to THDUMP
    old = M(03620); weight[0] = M(03610); weight[1] = M(03611);
    printf("%d %.0f\n", value(M(03614)), read_dp(03610, DP));
}

static void ticks_vector(int addr) {
    for (int i = 0; i < 6; i += 2) printf(" %.0f", read_dp(addr+i, DP));
}

static void average_g(void) {
    M(0120) = M(0166) = 0401;
    put(01247, 200, DP); // PGUIDE
    run(033, 02217, 02254); // GETABVAL through MASSMON
    M(0120) = M(0166) = 0401;
    run(033, 03065, 02462); // MUNRVG through MUNRETRN
    if (M(0121)) { fprintf(stderr, "MUNRVG overflow\n"); exit(1); }
}

// Calibrated PIPA sample at GETABVAL, followed by the lunar branch of
// AVERAGEG. Omit the intervening IMU angle and job bookkeeping.
static void navigation(char mode) {
    int count[3];
    double mass;
    if (mode != 'A') {
        if (scanf("%lf", &mass) != 1) exit(2);
        init(mass);
    } else {
        // COPYCYC and COPYCYC2 register transfers at the previous boundary.
        for (int i = 0; i < 6; ++i) {
            M(03520+i) = M(03572+i); M(03526+i) = M(03600+i);
            M(01236+i) = M(03562+i);
        }
        M(01244) = M(03570); M(01245) = M(03571);
    }
    if (scanf("%d%d%d", count, count+1, count+2) != 3) exit(2);
    if (mode != 'A') {
        input_vector(03520, 16777216); input_vector(03526, 12800); // R, V
        input_vector(01236, 12800); // GDT/2
        input_vector(02324, 100.0/131072); // WM
    }
    for (int i = 0; i < 3; ++i) {
        M(0324 + 2*i) = word(count[i]); M(0325 + 2*i) = 0; // DELV
    }
    if (mode == 'I') {
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 3; ++j) {
                double x;
                if (scanf("%lf", &x) != 1) exit(2);
                M(01452 + 2*j + i) = word(lround(x * (i ? 512 : 32) * 16384));
            }
        }
        M(01075) = 031000;
        run(006, 03263, 03330); // 1/PIPA through compensation of all three axes
    }
    average_g();
    printf("%.0f", read_dp(03570, DP)); // MASS1
    ticks_vector(03572); ticks_vector(03600); ticks_vector(03562); // R1S, V1S, GDT1/2
    ticks_vector(03536); ticks_vector(03733); // UNIT/R/, DELVS
    printf(" %.0f %.0f %.0f\n", read_dp(03471, DP), read_dp(03473, DP), read_dp(03534, DP));
}

// Load SETPOS antenna misalignments and R12 gains directly from the
// Apollo 11 prelaunch load (pp. 8, 9 and 14).
static void antenna(int pos) {
    static const int calibration[] = {
        0,01717,01027,04204,01022,04,01414,0116,
        011463,011463,011463,06315,06315,06315,03146
    };
    for (size_t i=0; i < sizeof calibration / sizeof *calibration; ++i)
        M(02520+i) = calibration[i];
    M(03420) = 035610; M(03421) = 013146;
    M(0) = pos == 1 ? 0 : 2;
    run(033, 03740, 03776); // SETPOS to TC LRADRET
}

static void body_axes(void) {
    M(0766)=M(033); M(0770)=M(034); M(0772)=M(032);
    run(023,03615,03645); // QUICTRIG
    M(0)=02145;
    run(010,02037,02212); // FLESHPOT -> XNBPIP, YNBPIP, ZNBPIP
}

// Let MUNRVG form UNIT/R/ and HCALC from a stationary sample. Even on
// the X axis the computed radius can be one count below the input radius.
static void radar_fix(double height) {
    body_axes();
    M(0120) = M(0166) = 0401;
    vector(03520,RADIUS+height,0,0,16777216);
    vector(01236,0,0,0,12800);
    put(01247,200,DP);
    run(033,03065,02462); // MUNRVG
}

static void radar(char mode) {
    int pos;
    if (scanf("%d", &pos) != 1) exit(2);
    init(8000);
    antenna(pos);
    if (mode == 'B') {
        ticks_vector(02272); // HBEAMNB
        ticks_vector(02244); ticks_vector(02236); ticks_vector(02230); // VX, VY, VZ
        putchar('\n');
        return;
    }
    int enabled, measurement;
    if (scanf("%d%d", &enabled,&measurement) != 2) exit(2);
    M(0107) = (pos == 2 ? 02000 : 0) | (enabled ? 0200 : 0);
    M(0120) = M(0166) = 0401;
    if (mode == 'H') {
        double h;
        if (scanf("%lf",&h) != 1) exit(2);
        gimbals(032);
        radar_fix(h);
        M(0120) = M(0166) = 0401;
        put(03654,measurement,DP);
        run(033,03165,03310); // POSUPDAT to VMEASCHK
        printf("%.0f %d",read_dp(03664,DP),M(03671)); // DELTAH, LRRCTR
        ticks_vector(03572);
    } else {
        int program, axis, age, p[3];
        if (scanf("%d%d%d%d%d%d", &program, &axis, &age, p,p+1,p+2) != 6) exit(2);
        M(01011) = program; M(03651) = axis; // VSELECT
        put(03652,measurement,DP); put(02252,age,DP); // VMEAS, LRVTIME
        for (int i = 0; i < 3; ++i) M(02257+i) = word(p[i]); // PIPTEM
        input_vector(03526,12800); // V at the start of the interval
        for (int i = 0; i < 6; ++i) M(03600+i) = M(03526+i); // V1S
        double speed;
        if (scanf("%lf",&speed) != 1) exit(2);
        put(03471,speed,12800);
        gimbals(02254); // LRXCDU, LRYCDU, LRZCDU
        run(033,03315,03514); // VELUPDAT to VALTCHK
        printf("%d %d", M(03673), (M(0107) & 04000)!=0);
        ticks_vector(03600);
    }
    if (M(0121)) { fprintf(stderr, "R12 overflow\n"); exit(1); }
    putchar('\n');
}

// Consecutive R12 readings on a stationary hover fix, without intervening
// inertial propagation. Retain both pairs of failure counters, the two
// warning flags, VXINH and the corrected navigation registers.
static void radar_history(void) {
    char axes[33];
    int enabled;
    if (scanf("%d%32s", &enabled, axes) != 2) exit(2);
    init(8000);
    antenna(2);
    radar_fix(100);
    M(0107) = 02000 | (enabled ? 0200 : 0);
    M(01011) = 64;
    vector(03600,0,0,0,12800); // V1S at rest, no accumulated motion
    put(03471,0,12800);
    for (int i=0; axes[i]; ++i) {
        int count;
        if (scanf("%d", &count) != 1) exit(2);
        M(0120) = M(0166) = 0401;
        if (axes[i] == 'H') {
            put(03654,count,DP);
            run(033,03165,03310);
        } else {
            if (axes[i] < 'X' || axes[i] > 'Z') exit(2);
            M(03651) = 'Z' - axes[i];
            put(03652,count,DP);
            run(033,03315,03514);
        }
        if (M(0121)) { fprintf(stderr, "R12 history overflow\n"); exit(1); }
        if (i) putchar(' ');
        printf("%d", M(0107) & 3); // HFLSHFLG, VFLSHFLG
        ticks_vector(axes[i] == 'H' ? 03572 : 03600);
    }
    putchar('\n');
}

// Undocked descent stage, no jet failures or off-axis engine torque.
// Let the assembly generate its own inertia and switching parameters.
static void inertia(double mass, int db) {
    init(mass);
    M(03000) = 02357; // FULLAPS, from fresh start
    M(01346) = db;
    run_bank(6,020,02463,02656); // 1/ACCS through JACCUV
    run_bank(6,020,03231,03672); // 1/ACCONT through 1/ACCRET
}

static void fire(int axis, int e, int edot) {
    M(03105) = word(axis); M(03100) = 0; // AXISCTR, SENSETYP (maximum jets)
    M(03352) = word(e); M(03027) = word(edot);
    run_bank(6,017,03252,03502); // TJETLAW through RETURNTJ
    printf("%d %d",value(M(03341)),value(M(03125+axis))); // FIREFCT, TJET
}

static void jets(void) {
    int axis, db, e, edot;
    double mass;
    if (scanf("%lf%d%d%d%d", &mass,&axis,&db,&e,&edot)!=5) exit(2);
    inertia(mass,db);
    for (int i=0; i<4; ++i) printf("%d ",value(M(03130+i)));
    printf("%d %d ",value(M(03227)),value(M(03230))); // COEFFQ, COEFFR
    fire(axis,e,edot);
    putchar('\n');
}

static void body_error(int *v) {
    if (scanf("%d%d%d",v,v+1,v+2)!=3) exit(2);
    M(RegA) = SignExtend(word(v[1])); M(RegL) = SignExtend(word(v[2]));
    run_bank(6,017,03146,03172); // ROT-TOUV
    v[1] = value(OverflowCorrected(M(RegA)));
    v[2] = value(OverflowCorrected(M(RegL)));
}

static void jet_sample(void) {
    int e[3], edot[3];
    body_error(e);
    body_error(edot);
    for(int i=0; i<3; ++i) {
        if(i) putchar(' ');
        fire(i-1,e[i],edot[i]);
    }
    putchar('\n');
}

static void couple(void) {
    int db;
    double mass;
    if (scanf("%lf%d",&mass,&db)!=2) exit(2);
    inertia(mass,db);
    jet_sample();
}

// Drive PINBALL with native display-register numbers, stopping before
// NVSUBEND. Return the relay codes, irrespective of the dirty bit.
static void pinball(int noun) {
    for (int i=0; i<12; ++i) M(01023+i)=077777;
    M(0123)=(noun==9 ? 5 : 6)*128 + noun; // NVTEMP
    cpu.InputChannel[7]=cpu.OutputChannel7=0100; // Fixed bank 41
    run_bank(2,031,03544,04202); // NVSUB1
    for (int i=0; i<10; ++i) printf("%d%c",abs(value(M(01023+i))) & 03777, i==9?'\n':' ');
}

static void dsky(void) {
    int noun, r1, r2, r3;
    if (scanf("%d%d%d%d",&noun,&r1,&r2,&r3)!=4) exit(2);
    init(8400.);
    switch (noun) {
    case 9:
        M(0375)=r1; M(0376)=r2; M(0377)=r3;
        break;
    case 60: case 63: case 64:
        if (noun==64) {
            M(03666)=r1/100; M(03667)=r1%100;
        } else put(noun==63 ? 03471 : 02262,r1,DP);
        put(03473,r2,DP);
        put(noun==63 ? 03774 : 03534,r3,DP);
        break;
    case 66:
        put(02206,r1,DP); // RSTACK +6
        cpu.InputChannel[033] = (3-r2) << 5;
        break;
    case 67:
        put(02200,r1,DP); put(02202,r2,DP); put(02204,r3,DP); // RSTACK X, Y, Z
        break;
    case 68:
        put(02624,r1,DP); put(03475,r2,DP); put(03664,r3,DP);
        break;
    default: exit(2);
    }
    pinball(noun);
}

// Start like STARTSB. Each request stops at ENDFIND or WHIMPER.
static int queue_jobs(const char *jobs) {
    for(int i=0;i<8;i++) M(0167+12*i)=077777;
    for(int i=0;i<5;i++) M(0400+44*i)=0400+44*i;
    M(067)=077777;
    int accepted=0;
    for(int i=0;jobs[i];++i) {
        int prio=0, vac=1;
        switch(jobs[i]){
        case 's': prio=020; break;
        case 'g': prio=021; break;
        case 'r': prio=022; break;
        case 'd': prio=030; vac=0; break;
        case 'b': prio=1; vac=0; break;
        case 'c': prio=1; break;
        default: exit(2);
        }
        M(063)=(prio<<9)+(vac ? 0 : 0110); // NEWPRIO
        M(065)=02000+i; M(066)=02000; // dummy 2CADR
        if (!run_bank(0,1,vac ? 02601 : 02625,05160)) break;
        accepted++;
    }
    return accepted;
}

static void executive(void) {
    char jobs[32];
    int fail[3];
    if (scanf("%31s%d%d%d", jobs, fail, fail+1, fail+2)!=4) exit(2);
    init(8400.);
    for(int i=0;i<3;i++) M(0375+i)=fail[i];
    int accepted=queue_jobs(jobs);
    printf("%d %d %d %d %d\n",accepted,M(067)/12,M(0375),M(0376),M(0377));
}

// Re-enter at ENEMA, the POSTJUMP destination of WHIMPER. Leave clocks
// stopped while inspecting the queues immediately before ENDRSTRT.
static void restore_descent(int age, char state) {
    for(int i=0;i<6;i++) {M(0752+i*2)=077777; M(0753+i*2)=0;}
    int phase=state=='s'?4:3; // 5.4 REREADAC + SERVICER, 5.3 REREADAC alone
    M(0762)=word(-phase); M(0763)=phase;
    M(025)=500; M(01063)=word(-(500-age)); // TIME1 and TBASE5
    cpu.ScalerCounter=-10000000;
    if(state=='g') run(031,02462,02467); // LUNLAND protects guidance in group 3
    run(5,02765,02641); // ENEMA -> STARTSB1, GOPROG3, RESTARTS -> ENDRSTRT
    if(M(01410)!=05240 || M(01412)!=03614 || M(01413)!=076067 ||
       M(01414)!=05240 || M(0167)!=030110 || M(0164)!=03534){
        fprintf(stderr,"Unexpected jobs after restart (%c, %d cs)\n",state,age);
        exit(1);
    }
}

static void recovery(void) {
    int age;
    char state, load;
    if(scanf("%d %c %c",&age,&state,&load)!=3)exit(2);
    init(8300);
    M(01011)=66; M(075)=04000; // MODREG and RODFLAG
    queue_jobs(load=='b' ? "bbbbbbbbb" : "cccccc");
    restore_descent(age,state);
    int jobs=0, vac=0;
    for(int i=0;i<8;i++) jobs+=M(0167+12*i)!=077777;
    for(int i=0;i<5;i++) vac+=M(0400+44*i)==0;
    int remaining=040000-M(RegTIME3)+1-value(M(01400));
    int second=jobs==2?M(0167+12)>>9:0;
    if((second==020 && M(0164+12)!=02206) || (second==021 && M(0164+12)!=02467))exit(1);
    if(M(01011)!=66 || (M(075)&04000))exit(1);
    printf("%d %d %d %d %d %d\n",M(0375),jobs,vac,remaining,M(0167)>>9,second);
}

// Simultaneous WAITLIST calls. Keep TIME3 stationary between requests.
static void waitlist(void) {
    int count, accepted=0;
    if(scanf("%d",&count)!=1 || count<1 || count>10) exit(2);
    init(8400.);
    M(RegTIME3)=0201; // more than 16250 cs to the next interrupt
    for(int i=0;i<8;++i) M(01400+i)=057777;
    for(int i=0;i<9;++i) {
        M(01410+2*i)=05240; M(01411+2*i)=04063; // SVCT3 at bottom
    }
    for(int i=0;i<count;++i) {
        int delay;
        if(scanf("%d",&delay)!=1)exit(2);
        M(RegA)=delay; M(RegQ)=0300;
        M(0300)=02000+i; M(0301)=02003;
        cpu.ScalerCounter=-10000000;
        if(!run_bank(3,1,05203,05215)) break; // WAITLIST through LVWTLIST
        accepted++;
    }
    printf("%d %d",accepted,M(0375));
    if(!M(0375)){
        int t=040000-M(RegTIME3);
        for(int i=0;i<count;++i) {
            printf(" %d %d",t,M(01410+2*i)-02000);
            if(i+1<count)t+=1-value(M(01400+i));
        }
    }
    putchar('\n');
}

// Native COUNT'EM increments and YNBPIP at the REDESIG boundary.
static void redesignate(void) {
    int elevation, azimuth;
    if (scanf("%d%d",&elevation,&azimuth)!=2) exit(2);
    init(8000.);
    input_vector(03520,16777216);
    input_vector(02153,2);
    M(0102)=040; M(03666)=99;
    M(01267)=word(elevation*0217); M(01266)=word(azimuth*01074);
    run(031,02704,03013);
    if(M(0121)){fprintf(stderr,"REDESIG overflow\n");exit(1);}
    ticks_vector(03634);
    putchar('\n');
}

static void systems(void) {
    char mode;
    while (scanf(" %c", &mode) == 1) {
        switch (mode) {
        case 'R': case 'T': controls(mode); break;
        case 'N': case 'I': case 'A': navigation(mode); break;
        case 'B': case 'H': case 'V': radar(mode); break;
        case 'F': radar_history(); break;
        case 'J': jets(); break;
        case 'K': couple(); break;
        case 'D': dsky(); break;
        case 'E': executive(); break;
        case 'X': recovery(); break;
        case 'W': waitlist(); break;
        case 'L': redesignate(); break;
        default: exit(2);
        }
    }
    if (!feof(stdin)) exit(2);
}
