# V/f Speed Control of a 4 kW Induction Motor Drive (MATLAB/Simulink)

A 5-stage Variable Frequency Drive (VFD) simulation built in **MATLAB R2024a** using **Simscape Electrical (Specialized Power Systems)**, progressing from a direct-on-line (DOL) motor test to a closed-loop V/f drive with third-harmonic injection, PI slip regulation, and AC line reactor THD mitigation.

## Objective

The objective of this project is to design and simulate a Variable Frequency Drive (VFD) for V/f speed control of a 4 kW, 400 V, 50 Hz, 1430 rpm squirrel-cage induction motor in MATLAB/Simulink (R2024a, Simscape Electrical).

1. Establish a baseline by testing the motor directly on a 3-phase supply under a step load (`26.7 N·m`).
2. Build the VFD power stage with a `440 V` diode rectifier, DC-link capacitor, IGBT/diode inverter, and `5 kHz` SPWM.
3. Implement open-loop V/f control with a soft ramp start, low-speed voltage boost, and third-harmonic injection to reduce starting current and achieve full `400 V` output.
4. Add closed-loop PI slip regulation to maintain constant speed (`1430 rpm`) under load disturbances.
5. Analyze and reduce input current harmonic distortion (THD) using a `5 mH` (~5%) AC line reactor.

## System Flow Diagram

```mermaid
flowchart LR
    subgraph Power["Power Path (High Voltage / Current)"]
        direction LR
        S["Source<br/>(440 V, 50 Hz, Yg)"] --> I["I_in_a<br/>(Current Sensor)"]
        I --> L["LineZ<br/>(5 mH, 0.2 Ω Reactor)"]
        L --> R["Rectifier<br/>(6-Diode Bridge)"]
        R --> C["C_dc<br/>(1000 µF DC Link)"]
        C --> Inv["Inverter<br/>(6-IGBT/Diode Bridge)"]
        Inv --> M["Motor<br/>(4 kW, 400 V, 4-Pole)"]
        LS["LoadStep<br/>(0 → 26.7 N·m at 1.3 s)"] --> M
    end

    subgraph Ctrl["Control & PWM Path (Signals)"]
        direction RL
        M --> BS["BusSel<br/>(wm, Te, is_a)"]
        BS --> Fb["WmToHz + FbDelay<br/>(f_r = wm/pi)"]
        Ref["F_ramp + F_sat<br/>(Ref: 1430 rpm)"] --> Err["SpeedErr<br/>(f_ref* - f_r)"]
        Fb --> Err
        Err --> PI["PI_Slip<br/>(Kp=0.15, Ki=2.0, ±5 Hz)"]
        Fb --> Sum["Fs_sum + Fs_sat<br/>(f_s = f_r + f_slip)"]
        PI --> Sum
        Sum --> VF["V/f + Boost<br/>(15 + 7.7·f_s → m)"]
        Sum --> Th["Angle & Wave<br/>(sin θ + 1/6 sin 3θ)"]
        VF --> Mod["ModProd<br/>(m × wave)"]
        Th --> Mod
        Mod --> PWM["5 kHz SPWM<br/>(Carrier, Comp, NotG, GateMux)"]
        PWM --> Inv
    end
```

### Build Progression Flow

```mermaid
flowchart LR
    S1["Stage 1<br/>DOL Motor + Step Load"] --> S2["Stage 2<br/>Rectifier + DC Link +<br/>IGBT Inverter + SPWM"]
    S2 --> S3["Stage 3<br/>Open-Loop V/f + Ramp +<br/>3rd-Harmonic Injection"]
    S3 --> S4["Stage 4<br/>Closed-Loop PI<br/>Slip Regulation"]
    S4 --> S5["Stage 5<br/>Line Reactor &<br/>Input Current THD"]
```

## Simulation Results (MATLAB R2024a)

| Stage | Script | Key Measured Results |
| :--- | :--- | :--- |
| 1. DOL (`400 V`, step load) | `stage1_motor_dol.m` | No-load: `1499.0 rpm`, Loaded: `1434.6 rpm`, `Te = 27.15 N·m`, Peak start: `80.8 A`, Loaded `Ia`: `7.94 A` RMS |
| 2. Rectifier + Inverter + SPWM (`440 V`) | `stage2_rectifier_inverter.m` | `Vdc = 615.4 V` (`17.3 Vpp` ripple), No-load: `1498.8 rpm`, Loaded: `1422.9 rpm`, `Te = 26.88 N·m`, Peak start: `75.4 A`, Loaded `Ia`: `8.40 A` RMS |
| 3. Open-loop V/f + Ramp + THI | `stage3_vf_thi.m` | `Vdc = 615.3 V` (`17.8 Vpp`), No-load: `1496.0 rpm`, Loaded: `1438.5 rpm`, `Te = 26.84 N·m`, Peak start: `38.7 A`, Loaded `Ia`: `8.07 A` RMS |
| 4. Closed-loop PI Slip Control | `stage4_pi_slip.m` | No-load: `1426.9 rpm` (`fs = 47.61 Hz`), Loaded: `1427.9 rpm` (`fs = 49.78 Hz`), `Te = 27.45 N·m`, Speed dip: `390.6 rpm`, Peak start: `70.3 A`, Loaded `Ia`: `7.92 A` RMS, `Vdc = 615.7 V` |
| 5. Input THD (`0.1 mH` vs `5.0 mH`) | `stage5_thd_reactor.m` | **Before (`0.1 mH`):** THD = `145.6%`, `Ia = 10.83 A` RMS, Peak = `32.1 A`, `H5 = 90.2%`, `H7 = 81.3%`, `Vdc = 615.7 V`<br/>**After (`5.0 mH`):** THD = `36.5%`, `Ia = 6.75 A` RMS, Peak = `11.1 A`, `H5 = 33.8%`, `H7 = 10.5%`, `Vdc = 577.3 V`, Speed = `1427.7 rpm` |

## Key Model Parameters

| Component | Value |
| :--- | :--- |
| Induction Motor | SPS Preset `15`: `4 kW` (`5.4 HP`), `400 V`, `50 Hz`, `1430 rpm`, 4-pole squirrel-cage |
| Input Supply (VFD stages) | `440 Vrms` L-L, `50 Hz`, grounded wye (`Yg`) |
| AC Line Reactor (`LineZ`) | Baseline: `0.05 Ω`, `0.1 mH` → Reactor (~5%): `0.2 Ω`, `5.0 mH` |
| DC Link (`C_dc`) | `1000 µF`, `0.05 Ω` ESR, precharged to `594 V` |
| Switching Frequency (`fsw`) | `5 kHz` (`5 µs` discrete solver step) |
| V/f & Boost | `Vll = 15 + (385/50)·f_s`, with `1/6` third-harmonic injection (`m_max = 2/√3`) |
| PI Slip Regulator (`PI_Slip`) | `Kp = 0.15`, `Ki = 2.0`, output clamped to `[-5, +5] Hz` (clamping anti-windup) |
| Rated Load Step (`LoadStep`) | `0 → 26.7 N·m` at `t = 1.3 s` |

## Repository Structure

| File | Description |
| :--- | :--- |
| `stage1_motor_dol.m` | Builds `vfd_4kw.slx` with the 4 kW motor on a direct `400 V` 3-phase supply and step load |
| `stage2_rectifier_inverter.m` | Updates the model with the `440 V` diode rectifier, DC link, IGBT/diode inverter, and `5 kHz` SPWM |
| `stage3_vf_thi.m` | Replaces fixed sine reference with ramped V/f control, `15 V` boost, and third-harmonic injection |
| `stage4_pi_slip.m` | Adds closed-loop PI slip regulation targeting `1430 rpm` |
| `stage5_thd_reactor.m` | Inserts `I_in_a`, runs `0.1 mH` vs `5.0 mH` reactor comparison, prints & plots FFT THD (`H2–H50`) |
| `vfd_4kw.slx` | Final saved Simulink model (Stage 5 with `5.0 mH` AC line reactor) |

## How to Run

**Requirements:** MATLAB R2024a with Simulink and Simscape Electrical (Specialized Power Systems).

To rebuild from Stage 1 and reproduce all results sequentially:

```matlab
stage1_motor_dol
stage2_rectifier_inverter
stage3_vf_thi
stage4_pi_slip
stage5_thd_reactor
```

Or open `vfd_4kw.slx` directly in Simulink to inspect and run the final closed-loop VFD model with the `5.0 mH` line reactor.
