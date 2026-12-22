# Actuators

`catalog.json` lists every actuator a robot spec may reference (schema: [`spec/actuator.schema.json`](../spec/actuator.schema.json)). `verified: true` means each number was read from the maker's own page or datasheet; `sources` names it. Checked on 2026-12-13.

## How the numbers were read

- **MyActuator:** the specs on myactuator.com sit in one tall image under each product page's "Technical Parameters" tab. Values were read from that image; its URL is in `sources`.
- **Peak torque:** where MyActuator's parameter sheet or product manual prints a peak torque, `peak_torque_nm` is that figure (X10-200, X8-120, RH-25; X4-36-L from the 2026 product catalog), read 22 Dec 2026 from the files listed in rj2910/kokalos `docs/myactuator_mit_limits.md` (66474e5). Two of them (X8-120, RH-25) are higher than the torque constant times peak current, and the X10-200's 200 N·m model figure is its stall torque, not its peak. Elsewhere each `notes` field says how `peak_torque_nm` was set: the torque in the model name, or the torque constant times the peak current, whichever is lower.
- **Serial-bus servos:** Feetech quotes stall and rated torque in kg·cm (×0.0980665 for N·m) and speed in s/60° (rpm = 10 / (s/60°)). ROBOTIS publishes stall torque only, so the XL330 has no `rated_torque_nm`.
- **Box servos** have no diameter: `size_mm` is a cylinder that encloses the servo for proxy CAD. `notes` give the real box.
- **Prices:** none recorded yet. A price goes in only with a source URL and date.

## Catalog changes from Wave 0

| id | Was | Now |
|---|---|---|
| `servo-30kgcm` | generic 30 kg·cm class | Feetech STS3215 12 V (C018): 2.94 N·m stall, 0.98 rated |
| `servo-20kgcm` | generic 20 kg·cm class | Feetech STS3215 7.4 V (C001): 1.91 N·m stall @6 V, 0.64 rated |
| `servo-6kgcm` | generic 6 kg·cm class | ROBOTIS XL330-M288-T: 0.52 N·m stall @5 V |
| `feetech-sts3250` | new | 4.90 N·m stall, 1.57 rated @12 V |
| `myactuator-x4-36-l` | listing | verified: rated 10.5, 24 V, 0.36 kg, 6×M3 on PCD 26 |
| `myactuator-x6-60` | new | verified: rated 20, peak 60, 0.82 kg, 12×M4 on PCD 44 |
| `myactuator-x8-120` | listing: peak 110 | verified: rated 43, **peak 105** (Kt × I_peak), 1.40 kg, 12×M4 on PCD 55 |
| `myactuator-x10-200` | new | verified: rated 60, peak 200, 1.64 kg, 12×M5 on PCD 72 |
| `myactuator-x12-320` | listing | **not on myactuator.com**; still unverified (reseller rated 85 added) |
| `myactuator-rh-25` | listing: peak 157 | verified: rated 108, **peak 142**, 2.42 kg, 110×89.5, 16×M4 on PCD 77 |
| `myactuator-rh-32` | listing | **not on myactuator.com** (RH series is 14/17/20/25); still unverified |
| `feetech-scs0009` | new (hand) | 0.226 N·m stall, 0.069 rated @6 V, 13.2 g, 23.2 × 12.1 × 25.25 mm, TTL bus, potentiometer |
| `feetech-sts3032` | new (hand) | 0.441 N·m stall, 0.147 rated @6 V, 20 g, 32 × 12 × 27.5 mm, TTL bus, coreless, 12-bit |
| `towerpro-mg90s` | new (face) | 0.177 N·m @4.8 V (0.216 @6.6 V), 13.4 g, 22.8 × 12.2 × 28.5 mm, PWM |
| `kst-x08h-plus` | new (face, quiet) | 0.475 N·m @7.4 V (0.373 @6 V), 9 g, 23.5 × 8 × 16.8 mm, coreless, PWM; $39.99 (KST store, 2026-12-14) |
| `savox-sh-0257mg-plus` | new (face) | 0.216 N·m @6 V, 14 g, 22.8 × 12.0 × 25.4 mm, digital, PWM, official STEP |

**Linear micro actuators (Actuonix PQ12, L12)** for the hand were requested. actuonix.com blocks automated access (Cloudflare) and no other official source was reachable, so none is in the catalog. The schema also has no `linear` kind and no force field: see the open questions in `docs/progress/wave1-actuators.md`.

## Official CAD (STEP) files

None of these has been downloaded. Each download needs the user's approval for that file (filename, source, size). The download pages do not show sizes; the sizes below are the `Content-Length` the server reports to a header-only request (checked 2026-12-14, decimal MB). Files go in `actuators/step/` (git-ignored) until their licence is checked.

MyActuator offers one zip per model on [downloads-xseries](https://www.myactuator.com/downloads-xseries) and [downloads-rhseries](https://www.myactuator.com/downloads-rhseries), labelled "2D/3D files" and/or "Motor Parameter". The pages do not list the zip contents, so whether each holds a STEP is unconfirmed. No licence or redistribution terms are stated.

| Model | Catalog id | File (suggested name) | Size | URL |
|---|---|---|---|---|
| RMD-X4-P36-36-E-L | `myactuator-x4-36-l` | `RMD-X4-P36-36-E-L 261019.zip` | 4.4 MB | https://www.myactuator.com/_files/archives/cab28a_8106ede9e38f497b8c12545bab3f95d5.zip |
| RMD-X4-P36-36 (V4, discontinued) | — | `RMD-X4-P36-36 260920.zip` | 2.0 MB | https://www.myactuator.com/_files/archives/cab28a_dcb58d860356468d817e06ffe8d248af.zip |
| RMD-X6-P20-60 | `myactuator-x6-60` | `RMD-X6-P20-60 260920.zip` | 2.4 MB | https://www.myactuator.com/_files/archives/cab28a_4231acdf891b41f3a56bb690f4c1d312.zip |
| RMD-X6-P20-50-E-L | — | `RMD-X6-P20-50-E-L 260924.zip` | 5.1 MB | https://www.myactuator.com/_files/archives/cab28a_395a011ea54e461ea4697ffc610bb76a.zip |
| RMD-X8-P20-120 | `myactuator-x8-120` | `X8-120 Motor Parameter 260920.zip` | 3.2 MB | https://www.myactuator.com/_files/archives/cab28a_2f52d96407934978a1b0e6c98b33a928.zip |
| RMD-X8-P20-150-E | — | `RMD-X8-P20-150-E 260920.zip` | 4.2 MB | https://www.myactuator.com/_files/archives/cab28a_8d855def8bc84e318cea8983d2665b58.zip |
| RMD-X10-P20-200-E | `myactuator-x10-200` | `RMD-X10-P20-200-E V4.1 260920.zip` | 7.7 MB | https://www.myactuator.com/_files/archives/cab28a_42e41abf73914f2dac51dcf8decf200b.zip |
| RH-14-100-E-N-D | — | `RH-14-100-E-N-D 260805.zip` | 29.6 MB | https://www.myactuator.com/_files/archives/cab28a_80d85177821b4840859a3f2f79269182.zip |
| RH-17-100-E-B-D | — | `RH-17-100-E-B-D 260805.zip` | 32.8 MB | https://www.myactuator.com/_files/archives/cab28a_e83c5096831240dbb0f680b9f6b2cfeb.zip |
| RH-20-100-E-B-D | — | `RH-20-100-E-B-D 260805.zip` | 38.5 MB | https://www.myactuator.com/_files/archives/cab28a_5ebf837a05c14a718f4c6611666c03ad.zip |
| RH-25-100-E-B-D | `myactuator-rh-25` | `RH-25-100-E-B-D 260805.zip` | 32.7 MB | https://www.myactuator.com/_files/archives/cab28a_bc732701dadf4512a0d917ecaab12747.zip |
| RMD-X12-P20-320, RH-32 | `myactuator-x12-320`, `myactuator-rh-32` | none offered | — | — |

Manuals and protocols (PDF bundles): [X V4 protocol + manual, 4.8 MB](https://www.myactuator.com/_files/archives/cab28a_a5b8b24b40ac4f6d87bae373b0de459a.zip), [X V4.1 protocol + 2026 catalogue, 4.9 MB](https://www.myactuator.com/_files/archives/cab28a_0316582549cf4af7942242e05309227c.zip), [RH dual-encoder protocol + manual, 10.4 MB](https://www.myactuator.com/_files/archives/cab28a_be98b58973d34f7aaa50bdf3f2aa12ed.zip).

Serial-bus servos:

| Model | Catalog id | Source | Size | URL |
|---|---|---|---|---|
| ROBOTIS XL330-M288-T | `servo-6kgcm` | official STP | not reported (link answers with a redirect page) | https://www.robotis.com/service/download.php?no=1987 |
| ROBOTIS XL430-W250-T (not in catalog) | — | official STEP | not reported | https://www.robotis.com/service/download.php?no=773 |
| Feetech STS3215 | `servo-30kgcm`, `servo-20kgcm` | **reseller** (Waveshare) STEP zip; Feetech publishes drawings and PDFs only | 0.57 MB | https://files.waveshare.com/upload/5/59/ST3215-3D.zip |
| Feetech STS3250 | `feetech-sts3250` | none found | — | — |
| Savox SH-0257MG+ | `savox-sh-0257mg-plus` | official STEP (Dropbox link on savox-servo.com) | not reported | https://www.dropbox.com/scl/fi/j0iuoavfya76yc1l8ampz/SH-0257MGP.STEP?rlkey=6q33e98obb65j74dc5uzyaswv&dl=0 |
| Feetech SCS0009, STS3032 | `feetech-scs0009`, `feetech-sts3032` | none (2D drawings and PDF datasheets only) | — | — |
| TowerPro MG90S | `towerpro-mg90s` | none found | — | — |
| KST X08H Plus | `kst-x08h-plus` | no STEP; "Technical Specification" download on the product page | — | — |
