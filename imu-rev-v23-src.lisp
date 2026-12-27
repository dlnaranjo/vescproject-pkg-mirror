; VESC controller IMU BROADCASTER + REVERSE reporter  —  VOPM (personalizado)
; -----------------------------------------------------------------------------
; *** v23 SOFTWARE REVERSE + KILL (app-commanded, latched) ***
; Adds two app-commanded overrides on top of the working v22 cruise, using the
; SAME RAM-only app-adc mechanism (reverts on reboot -> never a brick risk):
;   REVERSE (RV1/RV0): presses the firmware's reverse BUTTON (app-adc-override 2)
;     with the buttons detached (mode 2) -- the proven cruise path. Latched.
;   KILL    (KL1/KL0): detaches the ADC (mode 1) and forces the THROTTLE to 0
;     (app-adc-override 0 0) so the motor gets no current and COASTS -- the same
;     end result as David's physical kill switch (kill_sw_mode = ADC2-high, which
;     disables the motor with timeout_brake_current = 0, i.e. no braking). We do
;     NOT drive ADC2: on David's adc_ctrl_type 3 the decoded brake is unused and
;     the hardware kill reads the RAW pin, which software cannot set. Throttle=0
;     is the reliable software equivalent. The PHYSICAL kill stays fully intact.
; Both are LATCHED: they hold until the app sends the OFF command or the board
; reboots. KILL is the master: engaging it drops cruise and reverse; while killed,
; reverse is refused. All state changes happen in cc-tick (one thread, no races);
; the 100 Hz keep-alive re-asserts whatever is engaged. Reverse disarms cruise.
; -----------------------------------------------------------------------------
; *** v22 LOAD FIX (const-start/const-end to flash) ***  v21's cruise never ran:
; the whole 34 KB program loaded into the LispBM RAM heap, which ran out exactly
; at (defun cc-tick ...) (the largest function) -- so cc-tick and its two cruise
; threads were NEVER defined. Confirmed live via the v43 app console: cc-tick =
; variable_not_bound while everything up to cc-on-data was bound; cc-req stuck 1,
; cc-age frozen at its init 99. Fix: the large function groups are wrapped in
; const-start/const-end markers so their bodies move to FLASH, freeing the heap;
; MUTABLE global and every bufcreate buffer stays OUTSIDE the const blocks (VESC
; cannot reassign or write a value moved to flash). Behaviour is otherwise v21.
; -----------------------------------------------------------------------------
; *** v21 REAL CRUISE (carries the v20 brake fix) ***  CC1 (the app's cruise
; toggle) arms the firmware's OWN speed cruise: ride at the speed you want, arm
; cruise, release the throttle, and the firmware latches that rpm and holds it
; with its speed PID. This does NOT inject current; it presses the ADC app's
; cc_button (app-adc-override 3) and keeps it pressed at 100 Hz. Drops on throttle
; press, brake, reverse, any fault, CC0, or power-off; re-arming is always an
; explicit app action. Arms only above cc-min-erpm (DEBUG 100; 800 for real ride).
; app-adc-override is RAM-only and reverts on reboot: NOT a brick risk.
;
; Carries the v20 ROOT-CAUSE FIX for "cruise disarms instantly in every version":
; the brake disarm reads the RAW ADC2 volts via (get-adc 1) > 1.0, EXACTLY like
; the working dashboard (killActive = voltage2 > 1.0 in useDashboard.ts), NOT the
; decoded brake (get-adc-decoded 1), which is garbage on David's ADC2 config and
; read "brake pressed" forever -- that false brake disarmed cruise within one
; 25 Hz tick in v13-v18. cc-arm/cc-stop SPEAK raw-vs-decoded + fault + rev + erpm.
; -----------------------------------------------------------------------------
; ONE package, because the controller only holds ONE LISP package at a time:
; installing the IMU broadcaster would otherwise evict the reverse reporter.
; Merges lisp/imu-bcast-ctrl.lisp (verified running on David's controller,
; canId 8) + lisp/switch-reporter.lisp (written, never field-tested).
;
; 1) IMU  -> broadcast over CAN as standard-ID (11-bit) frames at 50 Hz, so the
;    Nanolog's LogUI can capture them and add IMU columns to its logs. Standard
;    IDs never collide with VESC's own protocol (which uses extended IDs).
;      CAN id 768 (0x300): roll,pitch,yaw  (int16, radians * 10000)
;      CAN id 769 (0x301): ax,ay,az        (int16, G * 1000)
;
; 2) REVERSE switch -> reported BOTH ways, so it works whichever path is live:
;      - send-data "SW,REV=x"  -> the phone app / driver dashboard indicator
;        (the app parses /REV=([01])/ in VescContext.attachLinkWatch).
;      - CAN id 770 (0x302), 1 byte 0/1 -> reaches the Nanolog even if the
;        custom-app-data path does not traverse the Nanolog<->CAN bridge, and
;        it can be LOGGED alongside the IMU.
;    Sampled at 50 Hz with a 2-tick (~40 ms) debounce, but EMITTED only when it
;    CHANGES, plus a slow ~1 s courtesy refresh (keeps the bus quiet and lets a
;    listener that joined late learn the current state).
;
; David's wiring (confirmed 2026-07-02): REVERSE switch on the RX pin, closes to
; GND (idle = pulled high; engaged = reads 0). UNVERIFIED ON HARDWARE: that
; pin-rx is free as GPIO (app_to_use = ADC, so the UART app is off) and that the
; polarity is this way round. If it reads inverted, flip rev-read.
;
; SAFETY: strictly READ-ONLY. Reads the IMU and one pin, sends CAN + app data.
; NEVER drives the motor, writes config, or touches firmware.
;
; The loops run as SEPARATE threads on purpose: if send-data ever errors
; (e.g. no comm port), only the reverse thread dies — the IMU keeps broadcasting.
;
; 4) CUT DIAGNOSTICS (v11: v10 + a counter of the firmware's SHUTDOWN ROUTINE; v10: v9 + effective current limits and the two FET sensors). None of VESC's 6 standard CAN status messages carry
;    the FOC internals (checked against comm_can.md), so there is no canget-* for
;    them: we broadcast them ourselves on standard ids. Every value is int16 with
;    the scale shown; every read goes through (trap) so a getter missing on this
;    firmware becomes 0 instead of killing the thread.
;    Why: the controller sometimes drops to exactly 0 A with the throttle held, no
;    fault code, and ignores the throttle until the motor has almost stopped. The
;    command chain (throttle -> app -> iq_set -> iq_target -> iq/vq -> PWM) shows
;    WHICH link goes dead, and hall / observer / BEMF angles show if the rotor
;    position was lost.
;      772  id, iq, vd, vq                      A*10, A*10, V*100, V*100
;      774  thr_dec, brk_dec, iq_set, id_set    dec*1000, dec*1000, A*10, A*10
;      775  iq_target, id_target, erpm_fast, erpm_faster    A*10, A*10, ERPM, ERPM
;      776  phase_motor, phase_hall, phase_observer, hall_raw    deg*10 x3, bits 0..7
;      777  err_observer_bemf, err_bemf_hall, phase_bemf, lambda    deg*10 x3, Wb*1e5
;      789  adc_range_ok, output_disabled, mod_cmd, mod_measured
;           1/0/-1(unavailable), 1/0/-1, |mod|*1000, |mod|*1000   (mod 0 = PWM off)
;      790  gyro x, y, z (deg/s*10), cut_kind (1 history rule, 2 demand rule, 3 both)
;      778  est_res, tmot_res, cut_cnt, ff_cnt  Ohm*1e5, Ohm/10, count, count  (~1.7 Hz)
;      779  uptime s (u32), fw major (u8), fw minor (u8), script version (u8)   (~1.7 Hz)
;      791  ah*100, wh, watcher_hz, diag_period_ms                              (~1.7 Hz)
;      792  EFFECTIVE current limits from (conf-get-limits): motor min, motor max, input min, input max   A*10   (5 Hz)
;      793  FET temperature sensor 1, sensor 2 (the filtered FET temp is their max)   degC*10, degC*10, then
;           sd_cnt = times the firmware ran its SHUTDOWN ROUTINE since boot (event-shutdown), sd_age = seconds*10
;           since the last one (-10 = never)                                                          (5 Hz)
;           Why: the Classic+ powers itself off when its power-switch input (a relay of David's) does not read
;           "pressed": shutdown.c do_shutdown() / smart_switch_thread call shutdown_save_and_hold() (-> this event),
;           then mc_interface_ignore_input_both(10000), i.e. the throttle is ignored for 10 s with no fault code.
;           If sd_cnt goes up at a cut, that routine is the cause; if it never moves, it is not.
;      780-788  FREEZE-FRAME of the last cut = 3 snapshots x 3 frames x 4 values
;               [thr iq_set iq_target iq | vq range_ok erpm_fast hall_raw |
;                phase_hall phase_observer phase_motor mod_cmd]
;               780 = PRE (30-60 ms before the trip), 783 = CUT (the sample that
;               tripped), 786 = POST (+0.1 s).
;    A 100 Hz watcher trips (and records cut_kind) on either rule, only while the
;    motor spins (|erpm| > 500) and duty < 0.85 (top speed legitimately drops iq):
;      1 history: iq was >= 40 A recently, now |iq| < 8 A, throttle still held
;      2 demand : iq_set >= 25 A but |iq| < 8 A for 3 ticks in a row (30 ms).
;                 Catches a cut that follows a slow current fade, where rule 1 has
;                 already forgotten the high current (12:00:29 on 2026-10-02).
;    A full snapshot is kept every 30 ms (two deep) so the PRE one exists. The diag thread repeats the three snapshots for ~5 s so the
;    10 Hz log cannot miss them. ff_cnt == cut_cnt means they are complete.
;    watcher_hz and diag_period_ms are the MCU-load gauge: if the watcher stays
;    near 100 and the diag period near 200 ms, the interpreter is keeping up.
;    Frame budget: IMU 20/s + diag 35/s + slow ~5/s (+15/s for 5 s after a cut).
;    The Nanolog's cost is per EVENT, not per bit, so a faster CAN bitrate would
;    not help. Rates are the two constants diag-dt / watch-dt below.
; -----------------------------------------------------------------------------

; Reverse switch closes to GND -> configure RX as input with pull-up.
(gpio-configure 'pin-rx 'pin-mode-in-pu)

; --- IMU -> CAN, 50 Hz ------------------------------------------------------
(define b-rpy (bufcreate 6))   ; allocate the two frames ONCE (no GC churn in the loop)
(define b-acc (bufcreate 6))

(defun imu-tick ()
    (progn
        (define rpy (get-imu-rpy))          ; (roll pitch yaw) radians
        (bufset-i16 b-rpy 0 (to-i (* (ix rpy 0) 10000.0)))
        (bufset-i16 b-rpy 2 (to-i (* (ix rpy 1) 10000.0)))
        (bufset-i16 b-rpy 4 (to-i (* (ix rpy 2) 10000.0)))
        (can-send-sid 768 b-rpy)
        (define acc (get-imu-acc))          ; (ax ay az) in G
        (bufset-i16 b-acc 0 (to-i (* (ix acc 0) 1000.0)))
        (bufset-i16 b-acc 2 (to-i (* (ix acc 1) 1000.0)))
        (bufset-i16 b-acc 4 (to-i (* (ix acc 2) 1000.0)))
        (can-send-sid 769 b-acc)))

; --- REVERSE switch -> app + CAN, on change (+ ~1 s refresh) ----------------
(define b-rev (bufcreate 1))   ; allocated ONCE too

(define rev-state 0)           ; last CONFIRMED state (0/1)
(define rev-cand 0)            ; candidate state being debounced
(define rev-cnt 0)             ; ticks the candidate has held
(define rev-age 99)            ; ticks since last emission (99 = emit on boot)

; Cruise state, forward-declared HERE (the real owner is the CRUISE section far
; below) so the PROVEN reverse thread can also report it. Why piggyback here: the
; app unlocks the cruise switch only when it receives a "CRUISE=" line, and over
; the Nanolog bridge the reverse thread's send-data is the path confirmed to
; reach the app (David's reverse indicator works). Emitting "CRUISE=" right next
; to "SW,REV=" guarantees it arrives whenever the reverse report does. Read-only.
(define cc-armed 0)

(defun rev-read ()
    (if (= (gpio-read 'pin-rx) 0) 1 0))     ; closed to GND = reverse engaged

(defun rev-emit ()
    (progn
        (bufset-u8 b-rev 0 rev-state)
        (can-send-sid 770 b-rev)
        (send-data (str-merge "SW,REV=" (if (= rev-state 1) "1" "0")))
        ; Piggyback the cruise state on the SAME send-data path (see cc-armed
        ; forward-declaration above): this is what unlocks the cruise switch in
        ; the app over the Nanolog, ~1/s via the reverse thread's refresh.
        (send-data (str-merge "CRUISE=" (if (= cc-armed 1) "1" "0")))
        (define rev-age 0)))

(defun rev-tick ()
    (progn
        (define r (rev-read))
        (if (= r rev-cand)
            (define rev-cnt (+ rev-cnt 1))
            (progn (define rev-cand r) (define rev-cnt 1)))
        (define rev-age (+ rev-age 1))
        (if (and (>= rev-cnt 2) (not (= rev-cand rev-state)))
            (progn (define rev-state rev-cand) (rev-emit))
            (if (>= rev-age 50) (rev-emit)))))

; --- CONTROLLER FAULT -> CAN, on change (+ ~1 s refresh) --------------------
; Broadcasts (get-fault) as a 1-byte CAN frame on standard id 771 (0x303) so the
; Nanolog can LOG the CONTROLLER's fault. The Nanolog's own (get-fault) is
; useless (it drives no motor). Emitted only when the code CHANGES, plus a ~1 s
; courtesy refresh, so a brief fault during a cut-out is captured at once without
; flooding the bus (idle traffic = 1 frame/s). get-fault returns a small code
; (<255) -> one byte is enough.
(define b-flt (bufcreate 1))   ; allocated ONCE (no GC churn)
(define flt-state 0)           ; last EMITTED fault code
(define flt-age 99)            ; ticks since last emission (99 = emit on boot)

(defun flt-emit ()
    (progn
        (bufset-u8 b-flt 0 flt-state)
        (can-send-sid 771 b-flt)
        (define flt-age 0)))

(defun flt-tick ()
    (progn
        (define f (get-fault))
        (define flt-age (+ flt-age 1))
        (if (not (= f flt-state))
            (progn (define flt-state f) (flt-emit))
            (if (>= flt-age 50) (flt-emit)))))

; --- CUT DIAGNOSTICS ---------------------------------------------------------
(define ctrl-ver 23)           ; script version: sent in frame 779 byte 6 (log column ctrl_ver), shown by the app
(define diag-dt 0.2)           ; s between diag frames (5 Hz). Lower only after the Nanolog proves it keeps up.
(define watch-dt 0.01)         ; s between watcher ticks (100 Hz)

; Helpers. d-num turns anything that is not a number (nil, an error list from
; trap, an array) into 0.0; d-sat clamps to int16; d-sc scales + clamps.
@const-start
(defun d-num (v)
    (if (or (eq (type-of v) type-list) (eq (type-of v) type-symbol) (eq (type-of v) type-array))
        0.0
        v))

(defun d-sat (x)
    (cond ((> x 32767.0) 32767)
          ((< x -32768.0) -32768)
          (true (to-i x))))

(defun d-sc (v k) (d-sat (* (d-num v) k)))

; Element i of a list result (phase-all, get-imu-gyro, sysinfo); 0.0 if not a list.
(defun d-ix (l i)
    (if (eq (type-of l) type-list) (d-num (ix l i)) 0.0))

; trap returns (exit-ok value) on success and (exit-error ...) on failure, NOT the bare
; value (v5/v6 forgot this and every diag column came out 0). d-ok unwraps: value or nil.
(defun d-ok (r)
    (if (and (eq (type-of r) type-list) (eq (ix r 0) 'exit-ok)) (ix r 1) nil))

; t -> 1, nil -> 0, getter missing or failed -> -1. Takes the RAW trap result.
(defun d-bool (r)
    (if (and (eq (type-of r) type-list) (eq (ix r 0) 'exit-ok))
        (if (ix r 1) 1 0)
        -1))

; Modulation magnitude * 1000 from an (alpha beta) pair; 0 means the PWM is off.
(defun d-mag (a b)
    (d-sat (* 1000.0 (sqrt (+ (* (d-num a) (d-num a)) (* (d-num b) (d-num b)))))))

; raw-hall 1 -> (bit0 bit1 bit2) as ints; packed to 0..7. 0 and 7 are invalid
; states, so a dropped hall line shows up as one of them.
(defun d-hall ()
    (let ((h (d-ok (trap (raw-hall 1)))))
        (if (eq (type-of h) type-list)
            (to-i (+ (d-num (ix h 0)) (* 2 (d-num (ix h 1))) (* 4 (d-num (ix h 2)))))
            0)))
@const-end

(define b-d (bufcreate 8))     ; ONE reusable 8-byte frame, used only by the diag thread

(defun d-put4 (a b c d)
    (progn
        (bufset-i16 b-d 0 a)
        (bufset-i16 b-d 2 b)
        (bufset-i16 b-d 4 c)
        (bufset-i16 b-d 6 d)))

; State shared by the watcher (writes) and the diag thread (reads).
(define cut-cnt 0)             ; cuts detected since boot
(define ff-cnt 0)              ; cut number whose 3 snapshots are complete
(define ff-send 0)             ; diag ticks left to repeat the freeze-frame
(define ff0 nil)               ; PRE
(define ff1 nil)               ; CUT
(define ff2 nil)               ; POST
(define w-p1 nil)              ; rolling history, newest
(define w-p2 nil)              ; rolling history, one older
(define w-hi 0.0)              ; recent high of iq, decays 3 % per tick
(define w-armed t)             ; re-armed once iq is > 20 A again
(define w-t -1)                ; watcher ticks since the trip, -1 = idle
(define w-n 0)
(define w-d 0)               ; consecutive ticks with demand but no delivery
(define w-kind 0)            ; which rule tripped last
(define w-loops 0)             ; watcher ticks since the last diag tick
(define w-hz 0.0)              ; measured watcher rate
(define d-ms 0.0)              ; measured diag period
(define d-t0 (systime))
(define dtick 0)

; Shutdown-routine detector. The firmware posts event-shutdown every time it runs
; shutdown_save_and_hold(), the first step of BOTH of its shutdown paths (hwconf/shutdown.c
; do_shutdown and the Classic+ smart_switch_thread). The handler only counts and stamps the time;
; it never calls shutdown-hold, so it cannot delay or change what the firmware does.
(define sd-cnt 0)              ; shutdown routines since boot
(define sd-t0 0)               ; (systime) of the last one

(defun sd-event-handler ()
    (loopwhile t
        (recv
            (event-shutdown (progn (define sd-cnt (+ sd-cnt 1)) (define sd-t0 (systime))))
            ((event-data-rx . (? cc-d)) (trap (cc-on-data cc-d)))   ; v13: app cruise command "CC1"/"CC0"
            (_ nil))))

; trap: if this firmware refuses the event the script must keep running without it.
(trap (progn (event-register-handler (spawn 256 sd-event-handler)) (event-enable 'event-shutdown) (event-enable 'event-data-rx)))

; One snapshot: 12 int16 values, same order as the header above.
@const-start
(defun d-snap ()
    (let ((pa (d-ok (trap (phase-all)))))
        (list
            (d-sc (d-ok (trap (get-adc-decoded 0))) 1000.0)
            (d-sc (d-ok (trap (get-iq-set))) 10.0)
            (d-sc (d-ok (trap (get-iq-target))) 10.0)
            (d-sc (d-ok (trap (get-iq))) 10.0)
            (d-sc (d-ok (trap (get-vq))) 100.0)
            (d-bool (trap (app-adc-range-ok)))
            (d-sc (d-ok (trap (get-rpm-fast))) 1.0)
            (d-hall)
            (d-sc (d-ix pa 7) 10.0)
            (d-sc (d-ix pa 0) 10.0)
            (d-sc (d-ok (trap (phase-motor))) 10.0)
            (d-mag (d-ok (trap (raw-mod-alpha))) (d-ok (trap (raw-mod-beta)))))))

(defun d-send-snap (s sid)
    (if (eq (type-of s) type-list)
        (progn
            (d-put4 (ix s 0) (ix s 1) (ix s 2) (ix s 3))
            (can-send-sid sid b-d)
            (d-put4 (ix s 4) (ix s 5) (ix s 6) (ix s 7))
            (can-send-sid (+ sid 1) b-d)
            (d-put4 (ix s 8) (ix s 9) (ix s 10) (ix s 11))
            (can-send-sid (+ sid 2) b-d))))
@const-end

(define b-up (bufcreate 8))

; Diag stream.
@const-start
(defun diag-tick ()
    (let ((pa (d-ok (trap (phase-all)))) (gy (d-ok (trap (get-imu-gyro)))) (el (secs-since d-t0)))
        (progn
            (define w-hz (if (> el 0.0) (/ w-loops el) 0.0))
            (define d-ms (* el 1000.0))
            (define w-loops 0)
            (define d-t0 (systime))
            (d-put4 (d-sc (d-ok (trap (get-id))) 10.0) (d-sc (d-ok (trap (get-iq))) 10.0)
                    (d-sc (d-ok (trap (get-vd))) 100.0) (d-sc (d-ok (trap (get-vq))) 100.0))
            (can-send-sid 772 b-d)
            (d-put4 (d-sc (d-ok (trap (get-adc-decoded 0))) 1000.0) (d-sc (d-ok (trap (get-adc-decoded 1))) 1000.0)
                    (d-sc (d-ok (trap (get-iq-set))) 10.0) (d-sc (d-ok (trap (get-id-set))) 10.0))
            (can-send-sid 774 b-d)
            (d-put4 (d-sc (d-ok (trap (get-iq-target))) 10.0) (d-sc (d-ok (trap (get-id-target))) 10.0)
                    (d-sc (d-ok (trap (get-rpm-fast))) 1.0) (d-sc (d-ok (trap (get-rpm-faster))) 1.0))
            (can-send-sid 775 b-d)
            (d-put4 (d-sc (d-ok (trap (phase-motor))) 10.0) (d-sc (d-ix pa 7) 10.0)
                    (d-sc (d-ix pa 0) 10.0) (d-hall))
            (can-send-sid 776 b-d)
            (d-put4 (d-sc (d-ix pa 6) 10.0) (d-sc (d-ix pa 8) 10.0)
                    (d-sc (d-ix pa 2) 10.0) (d-sc (d-ok (trap (get-est-lambda))) 100000.0))
            (can-send-sid 777 b-d)
            (d-put4 (d-bool (trap (app-adc-range-ok))) (d-bool (trap (app-is-output-disabled)))
                    (d-mag (d-ok (trap (raw-mod-alpha))) (d-ok (trap (raw-mod-beta))))
                    (d-mag (d-ok (trap (raw-mod-alpha-measured))) (d-ok (trap (raw-mod-beta-measured)))))
            (can-send-sid 789 b-d)
            (d-put4 (d-sc (d-ix gy 0) 10.0) (d-sc (d-ix gy 1) 10.0) (d-sc (d-ix gy 2) 10.0) w-kind)
            (can-send-sid 790 b-d)
            ; Effective current limits (speed, temperature, voltage, watt, BMS...). set_current_rel multiplies the throttle
            ; by lo_current_max, so a limit collapsing to ~0 gives iq_set = 0 with the throttle held and NO fault.
            (let ((lm (d-ok (trap (conf-get-limits)))))
                (progn
                    (d-put4 (d-sc (d-ix lm 0) 10.0) (d-sc (d-ix lm 1) 10.0) (d-sc (d-ix lm 2) 10.0) (d-sc (d-ix lm 3) 10.0))
                    (can-send-sid 792 b-d)))
            (define dtick (+ dtick 1))
            (if (= (mod dtick 3) 0)
                (let ((fw (d-ok (trap (sysinfo 'fw-ver)))))
                    (progn
                        (d-put4 (d-sc (d-ok (trap (get-est-res))) 100000.0)
                                (d-sc (/ (d-num (d-ok (trap (get-temp-mot-res)))) 10.0) 1.0)
                                cut-cnt ff-cnt)
                        (can-send-sid 778 b-d)
                        (bufset-u32 b-up 0 (to-i (secs-since 0)))
                        (bufset-u8 b-up 4 (to-i (d-ix fw 0)))
                        (bufset-u8 b-up 5 (to-i (d-ix fw 1)))
                        (bufset-u8 b-up 6 ctrl-ver)
                        (can-send-sid 779 b-up)
                        (d-put4 (d-sc (d-ok (trap (get-ah))) 100.0) (d-sc (d-ok (trap (get-wh))) 1.0)
                                (d-sat w-hz) (d-sat d-ms))
                        (can-send-sid 791 b-d))))
            ; The two FET temperature sensors apart (the filtered value is their maximum) + the shutdown-routine
            ; counter and its age (0.1 s units, -10 = never). Every tick (5 Hz) so a cut is timed to ~0.2 s.
            (d-put4 (d-sc (d-ok (trap (get-temp-fet 1))) 10.0) (d-sc (d-ok (trap (get-temp-fet 2))) 10.0)
                    (d-sat sd-cnt) (if (< sd-cnt 1) -10 (d-sat (* 10.0 (secs-since sd-t0)))))
            (can-send-sid 793 b-d)
            (if (> ff-send 0)
                (progn
                    (define ff-send (- ff-send 1))
                    (let ((k (mod ff-send 3)))
                        (cond ((= k 0) (d-send-snap ff0 780))
                              ((= k 1) (d-send-snap ff1 783))
                              (true (d-send-snap ff2 786)))))))))

; Watcher. Trips on: iq was high a moment ago, iq ~0 now, throttle held.
(defun watch-tick ()
    (let ((iq (d-num (d-ok (trap (get-iq)))))
          (a0 (d-num (d-ok (trap (get-adc-decoded 0)))))
          (ds (d-num (d-ok (trap (get-iq-set)))))
          (er (d-num (d-ok (trap (get-rpm-fast)))))
          (du (d-num (d-ok (trap (get-duty-abs))))))
        (progn
            (define w-loops (+ w-loops 1))
            (define w-n (+ w-n 1))
            (if (and w-armed (= (mod w-n 3) 0))
                (progn (define w-p2 w-p1) (define w-p1 (d-snap))))
            (define w-hi (if (> iq (* w-hi 0.97)) iq (* w-hi 0.97)))
            (define w-d (if (and (>= ds 25.0) (< (abs iq) 8.0) (> (abs er) 500.0) (< du 0.85))
                            (+ w-d 1)
                            0))
            (let ((r1 (and (>= w-hi 40.0) (< (abs iq) 8.0) (> a0 0.25) (> (abs er) 500.0) (< du 0.85)))
                  (r2 (>= w-d 3)))
                (if (and w-armed (or r1 r2))
                    (progn
                        (define w-armed nil)
                        (define w-kind (+ (if r1 1 0) (if r2 2 0)))
                        (define cut-cnt (+ cut-cnt 1))
                        (define ff0 w-p2)
                        (define ff1 (d-snap))
                        (define w-t 0))))
            (if (>= w-t 0) (define w-t (+ w-t 1)))
            (if (= w-t 10)
                (progn
                    (define ff2 (d-snap))
                    (define ff-cnt cut-cnt)
                    (define ff-send 24)
                    (define w-t -1)))
            (if (and (not w-armed) (> iq 20.0))
                (progn (define w-armed t) (define w-hi iq))))))
@const-end

; --- threads ----------------------------------------------------------------
; IMU rate: 10 Hz, NOT 50. At 50 Hz this sent 100 frames/s (two per tick) and a
; Nanolog running the IMU-aware LogUI woke up for every one of them — enough
; that its file listing stopped answering in time (David, 2026-08-04: the folder
; would not list at all with the patched LogUI, listed fine with the stock one,
; reproduced three times; everything else kept working). The CAN traffic itself
; was never the problem: the stock LogUI ignores these frames at firmware level
; and listed fine while this was still broadcasting. 10 Hz is well above what
; incline and bumps need at the logger's own sample rate, and cuts the Nanolog's
; wake-ups by 5x. Raise it only after confirming the logger keeps up.
(loopwhile-thd 120 t
    (progn
        (imu-tick)
        (sleep 0.1)))                        ; ~10 Hz (was 0.02 = 50 Hz)

(loopwhile-thd 150 t
    (progn
        (rev-tick)
        (sleep 0.02)))                       ; sample 50 Hz, emit on change

(loopwhile-thd 160 t
    (progn
        (flt-tick)
        (sleep 0.02)))                       ; sample 50 Hz, emit on change + ~1s refresh

(loopwhile-thd 280 t
    (progn
        (diag-tick)
        (sleep diag-dt)))                    ; 5 Hz diag stream (+ freeze-frame repeats)

(loopwhile-thd 300 t
    (progn
        (watch-tick)
        (sleep watch-dt)))                   ; 100 Hz cut watcher

; --- AUTOMATIC CRUISE (native firmware cruise, armed from the app) -----------
; v13+ (keep-alive added in v15). This does NOT drive the motor. It presses the firmware's OWN cruise-control
; button. In app_adc.c, when the motor is in a CURRENT control mode AND cc_button
; is held AND the throttle is released, the firmware latches the filtered rpm and
; holds it with its speed PID; it drops the instant the throttle is pressed or the
; brake applied. We press that button from LISP:
;   (app-adc-detach 2 1)    detach ONLY the buttons (the ADC keeps being read, so
;                           the real throttle still works and we can watch it)
;   (app-adc-override 3 1)  cc_button = ON   (channel 3 = cc, per app-adc-override)
; and release with (app-adc-override 3 0) + (app-adc-detach 0 0).
; The app sends "CC1" to arm and "CC0" to disarm over COMM_CUSTOM_APP_DATA; we
; report "CRUISE=1/0" back (like SW,REV) so the app checkbox mirrors the REAL state.
;
; SAFETY: the firmware itself drops cruise the instant the throttle is pressed or
; the brake applied. On top of that this watcher DISARMS (releases cc_button and
; reattaches) on throttle-press-after-release, brake, reverse or ANY fault, so
; cruise never re-engages on its own: re-arming is always an explicit app action.
; Cruise only arms above a minimum speed, and it holds SPEED (rpm), not current.
; All state changes happen in ONE thread (cc-tick); the data handler only posts a
; request, so the two threads never race on the cc_button.
; PREREQUISITES to verify on the controller before trusting it: the ADC app must be
; in a CURRENT ctrl-type with BUTTONS enabled (else the firmware ignores cc_button),
; and the app must be connected to THIS controller (so the command reaches here).

(define cc-deadband 0.05)      ; TPS movement (0..1) that counts as "moved" after release -> disarm
(define cc-release 0.03)       ; TPS below this = throttle released (cruise can take hold)
(define cc-min-erpm 800.0)     ; v23: restored to 800 for real riding (v16 had lowered it to 100 for bench testing)
(define cc-brake-thr 1.0)      ; v20: RAW ADC2 VOLTS above this = brake. Matches the WORKING dashboard (killActive = voltage2 > 1.0). The DECODED brake (get-adc-decoded 1) is unusable on David's inverted/odd ADC2 config -- that false "brake pressed" was disarming cruise instantly in EVERY version (and my v19 test).
(define cc-armed 0)            ; 1 = cruise armed (we are holding the cc_button)
(define cc-held 0)             ; 1 = throttle was released at least once since arming
(define cc-req -1)             ; app request: 1 arm, 0 disarm, -1 none (handler sets, cc-tick consumes)
(define cc-age 99)             ; ticks since last CRUISE= report

; v23 SOFTWARE REVERSE + KILL state (mutable globals, OUTSIDE the const block so
; they can be reassigned). Both LATCH until the app sends OFF or the board reboots
; (RAM-only override -> reboot clears it, so this can never brick). KILL is master.
(define sw-rev 0)              ; 1 = software reverse engaged (reverse button via override ch2)
(define sw-kill 0)             ; 1 = software kill engaged (throttle forced to 0, ADC detached)
(define sw-rev-req -1)         ; app request: 1 on, 0 off, -1 none (handler sets, cc-tick consumes)
(define sw-kill-req -1)        ; app request: 1 on, 0 off, -1 none
(define sw-age 99)             ; ticks since last REVO=/KILLO= report

@const-start
(defun cc-thr () (d-num (d-ok (trap (get-adc-decoded 0)))))   ; throttle 0..1
(defun cc-brk-raw () (d-num (d-ok (trap (get-adc 1)))))      ; v20: RAW ADC2 volts -- exactly what the working dashboard reads for the brake
(defun cc-erpm () (d-num (d-ok (trap (get-rpm)))))            ; ERPM

(defun cc-report ()
    (progn
        (send-data (str-merge "CRUISE=" (if (= cc-armed 1) "1" "0")))
        (define cc-age 0)))

; v14: one short reason token the app can speak (CCWHY=...), so a blind test
; with the wheel in the air says WHY cruise did or did not hold instead of us
; guessing. Pure reporting; never changes behaviour.
(defun cc-why (tok) (send-data (str-merge "CCWHY=" tok)))

; v16: free-form line the app speaks verbatim (CCSAY=...), and a helper that
; turns a (trap ...) result into "ok"/"fallo" so cc-arm can say whether the
; override EXTENSIONS actually ran (on firmware < 6.05 they do not exist and the
; trap catches the error — that is the "nothing happens, no error" case).
(defun cc-say (txt) (send-data (str-merge "CCSAY=" txt)))
(defun ccok (r) (if (and (eq (type-of r) type-list) (eq (ix r 0) 'exit-ok)) "ok" "fallo"))

; v21 REAL CRUISE: arm only above cc-min-erpm, detach ONLY the buttons (mode 2) so
; the real throttle still reads, and press cc_button (override mode 3) so the
; firmware latches and holds the current rpm with its speed PID. Speaks the arm
; result PLUS the input snapshot (raw-vs-decoded brake, fault, rev) so a blind test
; is unambiguous. The 100 Hz thread below keeps the override alive; cc-tick stops.
(defun cc-arm ()
    (if (and (= cc-armed 0) (= sw-rev 0) (= sw-kill 0))
        (if (> (abs (cc-erpm)) cc-min-erpm)
            (let ((d (trap (app-adc-detach 2 1)))    ; detach ONLY the buttons (mode 2); the ADC keeps being read
                  (o (trap (app-adc-override 3 1))))  ; cc_button = pressed (mode 3) -> firmware holds the current rpm
                (progn
                    (define cc-armed 1)
                    (define cc-held 0)
                    (cc-say (str-merge "Crucero enganchado a " (str-from-n (abs (cc-erpm)) "%.0f") " erpm"))
                    (cc-report)))
            (progn
                (cc-say (str-merge "Crucero no engancho: velocidad " (str-from-n (abs (cc-erpm)) "%.0f")
                    " erpm, minimo " (str-from-n cc-min-erpm "%.0f")))
                (cc-report)))))

; Release the cruise button, reattach everything, and say why we stopped.
(defun cc-stop (reason)
    (if (= cc-armed 1)
        (progn
            (define cc-armed 0)           ; clear FIRST so the keep-alive loop stops re-asserting the override
            (trap (app-adc-override 3 0)) ; release the cc_button
            (trap (app-adc-detach 0 0))   ; mode 0 = reattach all peripherals (throttle works again)
            (define cc-held 0)
            (cc-say (str-merge "Crucero apagado: " reason
                ". freno crudo " (str-from-n (cc-brk-raw) "%.2f")
                " V, fallo " (str-from-n (get-fault) "%d")
                ", erpm " (str-from-n (cc-erpm) "%.0f")))
            (cc-report))))

; App command: "CC1" arm, "CC0" disarm. Parsed by raw bytes under (trap) so a short
; or odd payload can never crash the handler. Only posts a request; cc-tick acts.
(defun cc-on-data (data)
    (if (eq (type-of data) type-array)
        (let ((b0 (d-ok (trap (bufget-u8 data 0))))
              (b1 (d-ok (trap (bufget-u8 data 1))))
              (b2 (d-ok (trap (bufget-u8 data 2)))))
            (cond
                ((and (eq b0 67) (eq b1 67)) (define cc-req      (if (eq b2 49) 1 0)))     ; "CC" cruise
                ((and (eq b0 82) (eq b1 86)) (define sw-rev-req  (if (eq b2 49) 1 0)))     ; "RV" reverse
                ((and (eq b0 75) (eq b1 76)) (define sw-kill-req (if (eq b2 49) 1 0))))))) ; "KL" kill

; v23 report the software reverse + kill state to the app (like CRUISE=), so the
; app mirrors the REAL latched state by voice/indicator.
(defun sw-report ()
    (progn
        (send-data (str-merge "REVO=" (if (= sw-rev 1) "1" "0")))
        (send-data (str-merge "KILLO=" (if (= sw-kill 1) "1" "0")))
        (define sw-age 0)))

; v23 bench proof for the kill: speak erpm, throttle, motor current and fault right
; after engaging, so a wheel-in-the-air test confirms the motor actually went to 0.
(defun sw-say-kill ()
    (cc-say (str-merge "Kill activado. erpm " (str-from-n (abs (cc-erpm)) "%.0f")
        ", acel " (str-from-n (cc-thr) "%.2f")
        ", corriente " (str-from-n (d-num (d-ok (trap (get-current)))) "%.1f")
        " A, fallo " (str-from-n (get-fault) "%d"))))

; v23 SOFTWARE REVERSE: press the reverse button (override ch2) with the buttons
; detached (mode 2) -- the proven cruise path. Refused while killed; disarms cruise.
(defun sw-rev-on ()
    (if (and (= sw-rev 0) (= sw-kill 0))
        (progn
            (if (= cc-armed 1) (cc-stop "reversa-app"))
            (define sw-rev 1)
            (trap (app-adc-detach 2 1))      ; detach ONLY the buttons (mode 2)
            (trap (app-adc-override 2 1))    ; reverse button = pressed (channel 2)
            (trap (timeout-reset))
            (sw-report)
            (cc-say "Reversa activada por app"))))

(defun sw-rev-off ()
    (if (= sw-rev 1)
        (progn
            (define sw-rev 0)                ; clear FIRST so the keep-alive stops re-asserting
            (trap (app-adc-override 2 0))    ; release the reverse button
            (if (= cc-armed 0) (trap (app-adc-detach 0 0)))  ; reattach all (cruise, if any, owns the buttons)
            (sw-report)
            (cc-say "Reversa apagada por app"))))

; v23 SOFTWARE KILL: detach the ADC (mode 1) and force the throttle to 0 so the
; motor coasts -- the software equivalent of David's ADC2-high kill switch. Master:
; drops cruise and reverse. Latched until KL0 or reboot. No holding current.
(defun sw-kill-on ()
    (if (= sw-kill 0)
        (progn
            (define sw-kill 1)
            (if (= cc-armed 1) (progn (define cc-armed 0) (trap (app-adc-override 3 0))))  ; drop cruise
            (if (= sw-rev 1)   (progn (define sw-rev 0)   (trap (app-adc-override 2 0))))  ; drop reverse
            (trap (app-adc-detach 1 1))      ; detach the ADC (mode 1) -> physical throttle ignored
            (trap (app-adc-override 0 0.0))  ; throttle forced to 0 -> no current, motor coasts
            (trap (timeout-reset))
            (sw-report)
            (sw-say-kill))))

(defun sw-kill-off ()
    (if (= sw-kill 1)
        (progn
            (define sw-kill 0)               ; clear FIRST so the keep-alive stops re-asserting
            (trap (app-adc-override 0 0.0))
            (trap (app-adc-detach 0 0))      ; reattach all -> the physical throttle works again
            (sw-report)
            (cc-say "Kill apagado, acelerador fisico restaurado"))))

(defun cc-tick ()
    (progn
        (if (= cc-req 1) (progn (define cc-req -1) (cc-arm)))
        (if (= cc-req 0) (progn (define cc-req -1) (cc-stop "apagado-app")))
        ; v23 software reverse + kill requests (same thread as cruise -> no detach race)
        (if (= sw-kill-req 1) (progn (define sw-kill-req -1) (sw-kill-on)))
        (if (= sw-kill-req 0) (progn (define sw-kill-req -1) (sw-kill-off)))
        (if (= sw-rev-req 1)  (progn (define sw-rev-req -1)  (sw-rev-on)))
        (if (= sw-rev-req 0)  (progn (define sw-rev-req -1)  (sw-rev-off)))
        (if (= cc-armed 1)
            (let ((thr (cc-thr)) (brk (cc-brk-raw)) (fl (get-fault)))
                (progn
                    ; v15: the 100 Hz thread below keeps the override alive; this 25 Hz
                    ; thread only decides when to STOP. v20 brake fix: brk is the RAW ADC2
                    ; volts (cc-brk-raw), like the dashboard -- NOT the decoded value.
                    (if (< thr cc-release) (define cc-held 1))
                    (cond ((> brk cc-brake-thr) (cc-stop "freno"))
                          ((= rev-state 1) (cc-stop "reversa"))
                          ((not (= fl 0)) (cc-stop (str-merge "fallo-" (str-from-n fl "%d"))))
                          ((and (= cc-held 1) (> thr cc-deadband)) (cc-stop "acelerador"))))))
        (define cc-age (+ cc-age 1))
        (if (>= cc-age 25) (cc-report))
        ; v23 periodic refresh of the software reverse/kill state (~1/s)
        (define sw-age (+ sw-age 1))
        (if (>= sw-age 25) (sw-report))))
@const-end

(loopwhile-thd 150 t
    (progn
        (cc-tick)
        (sleep 0.04)))                       ; ~25 Hz cruise watcher + CRUISE= report

; v15 OVERRIDE KEEP-ALIVE, 100 Hz. On firmware 6.05+ the ADC app stops resetting
; the motor command timeout while anything is detached, so the cc_button override
; must be RE-ASSERTED faster than that timeout or the firmware drops it a fraction
; of a second after arming (that was the v13 bug: armed once and never refreshed).
; This thread only READS cc-armed and re-sends the override + timeout-reset; it
; NEVER changes cruise state, so it does not race cc-tick on the button (cc-arm/
; cc-stop still own every state change). If the script dies, the firmware's own
; command timeout drops cruise within a fraction of a second.
(loopwhile-thd 150 t
    (progn
        (if (= cc-armed 1)
            (progn
                (trap (app-adc-override 3 1))
                (trap (timeout-reset))))
        ; v23 keep the software reverse / kill overrides alive too (latched)
        (if (= sw-rev 1)
            (progn
                (trap (app-adc-override 2 1))
                (trap (timeout-reset))))
        (if (= sw-kill 1)
            (progn
                (trap (app-adc-override 0 0.0))
                (trap (timeout-reset))))
        (sleep 0.01)))                       ; 100 Hz override keep-alive (v15, v23 rev+kill)
