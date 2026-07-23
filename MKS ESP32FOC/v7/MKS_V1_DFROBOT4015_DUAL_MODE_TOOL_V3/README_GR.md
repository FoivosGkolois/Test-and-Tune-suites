# MKS V1 + DFRobot 4015 — Dual Mode Tool V3

## Τι συνδυάζει

Το V3 κρατά και τις δύο χρήσιμες λειτουργίες:

### Voltage FOC commissioning

```text
encoder angle + direct Uq command
```

Ο encoder κρατά σωστή ηλεκτρική γωνία. Το current sensing μετρά `Iq/Id`, αλλά
δεν κλείνει current loop.

Tests:

```text
+Uq → 0 → −Uq
timed Uq
```

### Closed-loop current / effort

```text
effort × Iq limit → Iq target
encoder + measured Iq/Id → adjustable current PI → Uq/Ud
```

Tests:

```text
+Iq → 0 → −Iq
timed effort/current
```

## Τι έδειξε το τελευταίο V2 test

- Το fast/slow separation λειτουργεί: περίπου `3.56 kHz` αντί για `33 Hz`.
- Η command chain λειτουργεί: requested/applied/target/current_sp έφτασαν `±4 A`.
- Με `P=10`, `I=2`, `Tf=0.002`, το measured Iq έφτασε περίπου `2–3 A`.
- Το θετικό τμήμα είχε μεγάλο `Id`, άρα το current mode δεν είναι ακόμη
  σωστά ρυθμισμένο/επικυρωμένο και το `4 A` unloaded test δεν είναι κατάλληλο
  πρώτο commissioning test.
- Το μοτέρ επιτάχυνε πολύ, οπότε back-EMF και voltage saturation επηρέασαν
  έντονα το current tracking.

Γι’ αυτό το V3 ξεκινά πρακτικά από voltage commissioning και μετά περνά σε
χαμηλό current bench.

## Αρχιτεκτονική

```text
Exclusive init
→ fast hardware-owner FOC task
→ slow UART/telemetry task
```

Στο voltage mode γίνεται μία current measurement ανά slow motion step
(1 kHz). Στο current mode δεν γίνεται δεύτερη μέτρηση: χρησιμοποιείται η
μέτρηση που κάνει ήδη το `loopFOC()`.

## Πρώτη σειρά δοκιμών

1. Voltage bench:
   - `Uq = 0.5 V`
   - hold `1.2 s`
   - zero `0.5 s`

2. Current bench:
   - `Iq = 0.2 A`
   - hold `1.2 s`
   - zero `0.5 s`
   - PI αρχικά `10 / 2 / 0.002`, αλλά πλήρως ρυθμιζόμενο

3. Μετά:
   - `Iq = 0.5 A`
   - όχι απευθείας `4 A`

## Χρήση

Ανέβασε:

```text
firmware\MKS_V1_Dual_Mode_Tool_V3\MKS_V1_Dual_Mode_Tool_V3.ino
```

Μετά:

```text
00_INSTALL.bat
01_RUN_GUI.bat
```
