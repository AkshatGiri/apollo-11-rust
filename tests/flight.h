// Continuous sensor replay. One AGC instance carries navigation, LAND, CG,
// TTF, throttle history and any captured pilot rate through the descent.
// The harness replaces interrupt delivery, job dispatch and device I/O.

static void fresh_vac(void) {
    if (M(0121)) { fprintf(stderr,"Interpreter overflow in flight\n"); exit(1); }
    M(0120)=M(0166)=0401;
}

static void triplet(int *v) {
    if (scanf("%d%d%d",v,v+1,v+2)!=3) exit(2);
}

static void sensors(int antenna_position) {
    int counts[3], height, axis;
    triplet(counts);
    for (int i=0;i<3;++i) {
        M(0324+2*i)=word(counts[i]);
        M(0325+2*i)=0;
    }
    average_g();
    if(scanf("%d%d",&height,&axis)!=2)exit(2);
    if(height>=0 || axis>=0) {
        antenna(antenna_position);
        M(0107)=(M(0107)&04003) | 0200 | (antenna_position==2 ? 02000 : 0);
    }
    body_axes();
    if(height>=0) {
        fresh_vac();
        put(03654,height,DP);
        run(033,03165,03310); // POSUPDAT
    }
    if(axis>=0) {
        int sum, age, p[3];
        if(scanf("%d%d",&sum,&age)!=2)exit(2);
        triplet(p);
        gimbals(02254);
        M(03651)=axis;
        put(03652,sum,DP); put(02252,age,DP);
        put(01234,0,DP); // LRVTIME relative to the previous PIPTIME
        for(int i=0;i<3;++i)M(02257+i)=word(p[i]);
        fresh_vac();
        run(033,03315,03514); // VELUPDAT
    }
    // NOR29NOW recomputes both height displays after R12, then COPYCYC2
    // transfers position and velocity. Supply the R10 crossrange axis.
    fresh_vac();
    vector(03720,0,1,0,2); // UHYP
    run(033,02570,02663);
    for(int i=0;i<6;++i) M(01236+i)=M(03562+i);
    M(01244)=M(03570); M(01245)=M(03571);
}

// Substitute the measured PIPA interval and a local clock for interrupt
// handling. RODCOMP computes VDGVERT, HDOTDISP, HCALC1, /AF/ and /AFC/.
static void rate_pass(int cs) {
    int last[3];
    triplet(last);
    cpu.ScalerCounter=0; cpu.InputChannel[ChanSCALER1]=0;
    M(024)=0; M(025)=500;
    put(01234,500-cs%200,DP);
    put(03757,400,DP);
    for(int i=0;i<3;++i) {
        int n=(cs%200)?last[i]:0;
        M(037+i)=word(n); M(03763+i)=word(n-last[i]);
        M(01254+i)=0;
    }
    run(032,03275,03511);
    M(0)=SignExtend(M(0154)); M(1)=SignExtend(M(0155)); // DXCH MPAC
}

static void flight(void) {
    int origin=demo_ignition();
    double mass, acceleration;
    if(scanf("%lf%lf",&mass,&acceleration)!=2)exit(2);
    put(01244,mass,65536);
    input_vector(03520,16777216);
    input_vector(03526,12800);
    input_vector(01236,12800);
    input_vector(03536,2);
    // Display registers that accompany the supplied throttle-up fix.
    double speed, rate0, height;
    if(scanf("%lf%lf%lf",&speed,&rate0,&height)!=3)exit(2);
    put(03471,speed,12800); put(03473,rate0,12800);
    put(03534,height,16777216); put(03774,height,16777216);
    load_rate_parameters();
    M(0167)=035401;
    for(int i=1;i<8;++i)M(0167+12*i)=077777;
    int cs, previous=-200;
    while(scanf("%d",&cs)==1) {
        int pos, proceed, pitch, roll, clicks, manual;
        if(scanf("%d%d%d%d%d%d",&pos,&proceed,&pitch,&roll,&clicks,&manual)!=6)exit(2);
        gimbals(032);
        fresh_vac();
        if (!cs) body_axes();
        else if (!(cs%200)) sensors(pos);
        printf("%d %.0f",cs,read_dp(01244,DP));
        ticks_vector(03520); ticks_vector(03526); ticks_vector(01236);
        put(03560, origin+cs, DP);
        fresh_vac();

        // Let GUILDENSTERN read the switches and choose the vertical mode.
        // Skip the PHASCHNG and TWIDDLE scheduling calls at its destination.
        int rate=!manual && (M(01011)==66 || M(01011)==67 || clicks);
        cpu.InputChannel[030]=manual ? 020 : 0;
        cpu.InputChannel[031]=rate ? 0 : 010000;
        M(03746)=word(clicks);
        if (!(cs%200)) run(031,02467,manual?03545:rate?03543:02601);
        if(manual) {
            run_until(7,031,03547,032,03531); // P67VERT+2 through VHORCOMP
        } else if(rate) {
            rate_pass(cs);
        } else {
            M(01267)=word(0217*pitch); M(01266)=word(01074*roll);
            run(031,02601,03432); // GUILDRET through STEER?
            if(proceed) M(0102)|=040;
            if(cs==0) put(0,acceleration,625);
        }
        if(M(0121)){fprintf(stderr,"guidance overflow at %d\n",cs);exit(1);}
        int mode=M(01011);
        printf(" %d %.0f",mode,manual?0:read_dp(03463,DP));
        if(!manual && !rate) {
            printf(" %.0f",mode==65?0:read_dp(03642,DP));
            ticks_vector(03634);
        } else {
            printf(" %.0f %.0f %.0f 0",manual?0:read_dp(03644,DP),
                   read_dp(03473,DP),read_dp(manual?03534:03774,DP));
        }
        if(!manual) {
            cpu.ScalerCounter=0; cpu.InputChannel[ChanSCALER1]=0;
            M(025)=1000; M(03617)=1000-(cs-previous);
            M(01235)=M(03762)=971; // 30 cs delay measured inside THROTTLE
            run(031,(cs==0||rate)?02221:02216,02367);
            printf(" %d %.0f",value(M(03614)),read_dp(03610,DP));
            if(rate) run(032,03514,03531); // VHORCOMP
        } else printf(" 0 0");
        if(M(0121)){fprintf(stderr,"control overflow at %d\n",cs);exit(1);}
        printf(" %.0f",read_dp(02262,DP)); // VHORIZ
        printf(" %d %d %.0f %.0f",mode==64?value(M(03666)):0,mode==64?value(M(03667)):0,
               mode<=65?read_dp(03475,DP):0, mode<=65?read_dp(02624,DP):0);
        printf(" %d %d %d %d",M(0375),M(0376),M(0377),M(0107)&3);
        if(mode<=65) ticks_vector(03253); else printf(" 0 0 0"); // UNFC/2
        if(mode<=64) ticks_vector(03261); else printf(" 0 0 0"); // UNWC/2
        // Run PINBALL on a snapshot of the live registers. Revert the
        // display job's working area, bank selection and clock afterwards.
        static agc_t saved;
        saved=cpu;
        int jet_mass=4*value(M(01244)); // 1/ACCS sees only MASS, not MASS+1
        putchar(' ');
        pinball(mode<=64 ? mode : 60);
        cpu=saved;
        pinball(68); // Crew also requests a snapshot of range, time and DELTAH

        // A separate 100 ms controller clock runs from the body errors
        // observed in the synthetic plant between this pass and the next.
        int alarm, steps;
        if(scanf("%d%d",&alarm,&steps)!=2 || steps<1 || steps>20)exit(2);
        inertia(jet_mass,0554);
        for(int i=0;i<steps;i++) jet_sample();
        cpu=saved;
        if(alarm) {
            queue_jobs(alarm==01202 ? "bbbbbbbbb" : "cccccc");
            restore_descent(cs%200,'-');
            if (040000-M(RegTIME3)+1-value(M(01400)) != 200-cs%200)exit(1);
            // The harness finishes MMDSPLAY and allocates VAC1 again.
            M(0167)=035401;
            M(067)=0; // Active job, no swap pending.
            cpu.ScalerCounter=0;
        }
        previous=cs;
    }
    if(!feof(stdin))exit(2);
}
