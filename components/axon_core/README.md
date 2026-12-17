# Früherkennung der Tonhöhe mit Obertönen

Dieses Dokument beschreibt genau, wie `axon_core.c` die Tonhöhe **früher** erkennt, als es die einfache Grundperioden-Messung erlauben würde. Alle Code-Auszüge sind direkt aus dem Quelltext übernommen (Stand dieses Commits).

> **Wichtig vorab:** Die Früherkennung ist ein **optionaler Modus** (`axon_t.early_detect`, in der Firmware `CONFIG_AX_EARLY_DETECT`). In synthetischen Tests macht sie die Erkennung im Mittel um **16 %** schneller, erzeugt aber auch **mehr falsche erste Töne** und reagiert empfindlicher auf Übersprechen. Siehe Abschnitt 7. Ob das bei echten Tonabnehmern ein Gewinn ist, muss am echten Signal geprüft werden.

## 1. Das Problem

Eine tiefe Saite hat eine lange Periode: E2 (82,4 Hz) dauert 12,1 ms pro Schwingung. Die Grundmessung (siehe Abschnitt 2) braucht

1. einen Nulldurchgang als Startmarke,
2. einen zweiten gleichartigen Nulldurchgang, um **eine** Periode zu messen,
3. eine weitere Periode, damit zwei Messwerte übereinstimmen (Plausibilitätsprüfung),

also etwa **drei Perioden**. Bei E2 sind das **ca. 36 ms** plus Einschwingzeit der Filter. Bei hohen Tönen spielt das kaum eine Rolle, bei den tiefen Saiten schon.

## 2. Ausgangslage: der Grundtonpfad (F-Pfad)

Das Eingangssignal läuft durch einen 2-Pol-Resonator (resonanter Tiefpass), dessen Mitte der Grundfrequenz folgt. An dessen Ausgang `d` werden Nulldurchgänge mit linearer Interpolation gesucht, die Periode gleichartiger Durchgänge gemessen und in 1/256 Halbton umgerechnet. Dieser Pfad ist unverändert und arbeitet ohne Früherkennung genauso.

## 3. Die Idee

Ein Oberton mit der Ordnung *k* hat nur 1/*k* der Periode des Grundtons. Das 2. Harmonische von E2 (165 Hz) schwingt in 6,1 ms, das 3. (247 Hz) in 4,0 ms. Nulldurchgänge dieses Obertons liegen also **dichter** und liefern früher eine zuverlässige Periodenmessung.

Ein Oberton allein reicht aber **nicht**, um die Tonhöhe festzulegen: Eine gemessene Frequenz *f_h* kann *k*·f0 für mehrere *k* sein (165 Hz ist entweder der 2. Oberton von 82,5 Hz oder der Grundton von 165 Hz). Deshalb verwendet der Code den Oberton nur zum **Bestätigen**:

> Die Grundperiode P0 aus dem F-Pfad wird akzeptiert, sobald sie ein **ganzzahliges Vielfaches** (1 bis 8) der frisch gemessenen Oberton-Periode Ph ist. Dann muss nicht mehr auf eine zweite Grundperiode gewartet werden.

```
 x ──► DC-Sperre ──┬──► Resonator (Mitte = f0) ──► Nulldurchgang ──► Periode P0 ─┐
                   │                                                              ├─► P0 = k·Ph ?
                   └──► Bandpass (Mitte = 2·f0) ──► Nulldurchgang ──► Periode Ph ─┘      │ ja
                                                                                          ▼
                                                  zwei bestätigte Schätzwerte nahe einer Halbtonmitte
                                                                                          ▼
                                                                                    Note-On (früh)
```

## 4. Die Code-Abschnitte

### 4.1 Flankenqualifizierung (gemeinsam für beide Pfade)

Aus der Original-Firmware übernommen: Ein Nulldurchgang zählt nur, wenn seine Steilheit zwei abklingende Maxima seiner eigenen Polarität übertrifft und mindestens halb so steil ist wie die letzte Gegenflanke. Das unterdrückt Fehltrigger durch Oberwellen-Welligkeit. Beide Pfade benutzen dieselbe Funktion, jeweils mit eigenem Zustand (`sk` für den F-Pfad, `hk` für den Oberton-Pfad).

```c
/* ---- slope qualification [FW]: a crossing counts only if its slope beats two decaying maxima
 *      of its own polarity and is at least half as steep as the last opposite-polarity one ---- */
static bool slope_accept(axon_slope_t *k, bool rising, float slope)
{
    float *m1 = rising ? &k->r1 : &k->f1;
    float *m2 = rising ? &k->r2 : &k->f2;
    float opp2 = rising ? k->f2 : k->r2;
    *m1 *= 0.6875f;                                   /* 11/16 per crossing */
    if (slope > *m1) {
        *m1 = slope; *m2 *= 0.5f;                     /* 1/2 per accepted crossing */
        if (slope > *m2 && 2.0f * slope > opp2) { *m2 = slope; return true; }
    }
    return false;
}
```

### 4.2 Oberton-Bandpass

Ein Biquad-Bandpass (konstante Spitzenverstärkung 0 dB), dessen Mitte `harm_ratio × fc` ist. `fc` ist die aktuelle Mitte des Grundton-Resonators. Sie folgt der erkannten Tonhöhe, das Oberton-Band folgt also mit. Standard: `harm_ratio = 2,0`, `harm_q = 1,5`. Er wird bei jeder Filteraktualisierung (alle 8 Samples) neu berechnet und ist auf 0,4 × Abtastrate begrenzt.

```c
/* ---- harmonic band-pass: centre = harm_ratio * current fundamental estimate ---- */
static void harm_design(const axon_t *a, axon_string_t *s, float fc)
{
    float fh = fc * a->harm_ratio;
    if (fh > 0.40f * s->fs) fh = 0.40f * s->fs;
    float w0 = 2.0f * 3.14159265f * fh / s->fs;
    float alpha = sinf(w0) / (2.0f * a->harm_q);
    float a0 = 1.0f + alpha;
    s->h_b0 = alpha / a0;
    s->h_a1 = -2.0f * cosf(w0) / a0;
    s->h_a2 = (1.0f - alpha) / a0;
}
```

### 4.3 Oberton-Nulldurchgänge und Periode

Das gefilterte Signal wird pro Sample auf Vorzeichenwechsel geprüft, der Zeitpunkt wird wie im F-Pfad interpoliert (Einheit 1/256 Sample) und gleich qualifiziert. Der Pfad läuft **auf dem DC-gesperrten Eingang `y`**, nicht auf dem Resonatorausgang, damit die Obertöne noch enthalten sind.

```c
    /* ---- harmonic path: band-pass on the DC-blocked signal, same detector, shorter periods ---- */
    if (a->early_detect) {
        float hy = s->h_b0 * (y - s->h_x2) - s->h_a1 * s->h_y1 - s->h_a2 * s->h_y2;
        s->h_x2 = s->h_x1; s->h_x1 = y; s->h_y2 = s->h_y1; s->h_y1 = hy;
        float hp = s->h_prev; s->h_prev = hy;
        bool hr = (hp < 0.f && hy >= 0.f), hf = (hp > 0.f && hy <= 0.f);
        if (hr || hf) {
            float sl = fabsf(hy - hp);
            float fr = fabsf(hp) / sl;
            uint32_t ht = (s->n - 1u) * 256u + (uint32_t)(fr * 256.0f);
            if (slope_accept(&s->hk, hr, sl)) harm_crossing(s, hr, ht);
        }
    }
```

Eine Oberton-Periode gilt erst als **validiert** (`ph_est`), wenn zwei aufeinanderfolgende Perioden gleicher Polarität auf 4 % übereinstimmen. Das filtert Mischsignale heraus, in denen mehrere Obertöne gleichzeitig durchkommen:

```c
/* a harmonic zero crossing: two consecutive same-polarity periods that agree within 4 %
 * give a validated harmonic period ph_est                                                 */
static void harm_crossing(axon_string_t *s, bool rising, uint32_t t)
{
    bool *have = rising ? &s->hhave_r : &s->hhave_f;
    uint32_t *tp = rising ? &s->ht_r : &s->ht_f;
    int32_t *hp = rising ? &s->hper_r : &s->hper_f;
    if (*have) {
        int32_t P = (int32_t)(t - *tp);
        if (P > 0) {
            if (*hp > 0 && abs(P - *hp) * 25 < P) { s->ph_est = (P + *hp) / 2; s->ph_est_n = s->n; }
            *hp = P;
        }
    }
    *tp = t; *have = true;
}
```

### 4.4 Bestätigung der Grundperiode

`P0` ist die Periode aus dem F-Pfad (1/256 Sample). Bestätigt wird, wenn die Oberton-Periode jünger als 20 ms ist, `P0 / Ph` auf eine ganze Zahl zwischen 1 und 8 rundet und die Abweichung unter 4 % bleibt.

```c
/* is the fundamental period P0 an integer multiple (1..8) of the fresh harmonic period? */
static bool harmonic_confirm(const axon_string_t *s, int32_t P0)
{
    if (s->ph_est <= 0) return false;
    if ((s->n - s->ph_est_n) > (uint32_t)(0.020f * s->fs) + (uint32_t)(P0 >> 8)) return false;
    int k = (int)((float)P0 / (float)s->ph_est + 0.5f);
    if (k < 1 || k > 8) return false;
    return abs(P0 - k * s->ph_est) * 25 < P0;         /* within 4 % */
}
```

### 4.5 Einbindung in die Periodenmessung

Zuvor musste ein neuer Messwert zu einem **früheren** Messwert passen (Schwelle 140 = 0,55 Halbton). Jetzt genügt alternativ die Oberton-Bestätigung. Das Argument `hconf` wird an `on_pitch` weitergereicht.

```c
                bool hconf = a->early_detect && harmonic_confirm(s, P);
                bool valid = false; int32_t out = cur;
                if (*hok && abs(cur - ref_same) < 140)      { valid = true; out = (cur + ref_same) / 2; }
                else if (ok_other && abs(cur - ref_other) < 140) { valid = true; out = (cur + ref_other) / 2; }
                else if (hconf) { valid = true; out = cur; }
                *hist = cur; *hok = true;
                if (valid) on_pitch(a, i, out, hconf);
```

### 4.6 Früher Notenstart

Zwei aufeinanderfolgende **bestätigte** Schätzwerte, die sich um weniger als 90 (≈ 35 Cent) unterscheiden, lösen das Note-On aus, **ohne** die dritte Übereinstimmung und das Einrasten des Resonators abzuwarten. Drei zusätzliche Schutzbedingungen:

* der Pegel muss über der Einsatzschwelle liegen,
* der Resonator darf gerade nicht wandern (`fc_moving`), denn ein wandernder Filter verschiebt die Nulldurchgänge systematisch,
* beide Werte müssen nahe einer Halbtonmitte liegen (`early_snap`, Standard 64/256 = ±25 Cent). Gitarren sind in der Regel gestimmt, ein Wert mitten zwischen zwei Halbtönen ist daher wahrscheinlich ein verzerrter Anfangswert.

```c
    /* early start: two harmonic-confirmed estimates that agree within 35 cent */
    if (hconf) { s->early_p[s->early_i & 1] = pitch; s->early_i++; if (s->early_cnt < 2) s->early_cnt++; }
    if (a->early_detect && !s->on && s->early_cnt >= 2 && s->env > a->on_thresh &&
        !(a->adaptive && s->fc_moving) &&                 /* a sweeping filter shifts the crossings */
        abs(s->early_p[0] - s->early_p[1]) < 90 &&
        near_semitone(s->early_p[0], a->early_snap) && near_semitone(s->early_p[1], a->early_snap)) {
        int32_t em = (s->early_p[0] + s->early_p[1]) / 2;
        s->last_stable = em; s->last_stable_ok = true;
        note_start(a, i, em);
        return;
    }
```

```c
/* distance of a pitch (1/256 semitone) from the nearest semitone centre is <= tol */
static bool near_semitone(int32_t pitch, int32_t tol)
{
    int32_t frac = pitch & 255;                       /* 0..255, 0 = exactly on a semitone */
    if (frac > 128) frac = 256 - frac;
    return frac <= tol;
}
```

Nach dem frühen Start gilt weiter das Korrekturfenster: Zeigen drei übereinstimmende, eingerastete Schätzwerte innerhalb von 120 ms einen anderen Halbton, wird die Note neu gestartet.

## 5. Parameter

| Name (`axon_t`) | Standard | Bedeutung |
|---|---|---|
| `early_detect` | an in der Bibliothek, **in der Firmware per Kconfig** | Früherkennung ein/aus |
| `harm_ratio` | 2,0 | Bandmitte des Oberton-Bandpasses = `harm_ratio × f0` |
| `harm_q` | 1,5 | Güte dieses Bandpasses |
| `early_snap` | 64 | max. Abstand zur Halbtonmitte in 1/256 Halbton (64 = 25 Cent) |
| feste Konstanten im Code | 4 %, 20 ms, k ≤ 8, 90 | Periodentoleranz, Frische, Oberton-Ordnung, Schätzwert-Spanne |

## 6. Was die Früherkennung **nicht** löst

* **Oktavmehrdeutigkeit:** Wird derselbe Oberton in beiden Pfaden gemessen, bestätigt er sich selbst. Das Verfahren kann Oktavfehler nur teilweise abfangen (nicht ganzzahlige Verhältnisse werden verworfen, ganzzahlige nicht).
* **Asymmetrische Wellenform:** Bei der tiefen E-Saite lehnt die Flankenregel (`2·slope > Gegenflanke`) die fallenden Flanken ab, weil die angezupfte Welle asymmetrisch ist. Es bleiben nur steigende Flanken mit 12 ms Abstand. Eine Lockerung auf Faktor 3 (Makro `SLOPE_OPP`, Standard 2 wie im Original) senkt die Latenz der E-Saite ohne Früherkennung von 67 auf 57 ms, macht die A-Saite aber um 2,4 ms langsamer (Mittel über alle Saiten 33,6 → 31,7 ms, weiterhin 0 falsche Noten). Die Regel ist also nicht die einzige Bremse: für eine verlässliche Tonhöhe bleiben bei E2 etwa 3 Perioden (36 ms) plus Einschwingzeit.
* **Mischsignale:** Ein zu breites Oberton-Band lässt mehrere Obertöne gleichzeitig durch, dann stimmen aufeinanderfolgende Perioden nicht überein und `ph_est` wird erst spät gültig. Bandmitte und Güte beeinflussten die Gesamtlatenz im Test kaum (Latenz 26,7–28,4 ms über neun Kombinationen).

## 7. Messergebnisse (synthetische Signale)

Testaufbau: `test/host_test.c`, 102 Noten (6 Saiten, Leersaite bis 24. Bund), Abtastrate 8 kHz (Saiten 0–3), 16 kHz (Saiten 4–5), 10 Obertöne unterhalb der Nyquist-Grenze, Anschlagrauschen, Rauschboden, 50-Hz-Brummen, 12-Bit-Quantisierung.

| Saite | Latenz ohne Früherkennung | Latenz mit Früherkennung | falsche erste Noten (mit) |
|---|---|---|---|
| 0 (E tief) | 67,2 ms | 51,0 ms | 0 |
| 1 (A) | 42,5 ms | 38,7 ms | 0 |
| 2 (D) | 34,0 ms | 29,1 ms | 1 |
| 3 (G) | 23,1 ms | 20,9 ms | 0 |
| 4 (B) | 18,7 ms | 15,9 ms | 2 |
| 5 (e hoch) | 15,9 ms | 14,0 ms | 1 |
| **gesamt (Mittel)** | **33,6 ms** | **28,3 ms** | **4 von 102** |

Ohne Früherkennung: 0 falsche erste Noten. Eine falsche erste Note wird durch das Korrekturfenster nach ca. 10–20 ms korrigiert (Note-Off, dann richtige Note), ist aber kurz hörbar. Die Latenz ist die Zeit vom Beginn des Anschlags bis zum Note-On.

**Spielsituationen** (`test/scen_test.c`): Abdämpfen, Neuanschlag, Hammer-on, Saitenziehen und reines Rauschen verhalten sich mit Früherkennung wie ohne. **Eine Ausnahme:** Bei 20 dB Übersprechen einer Nachbarsaite (Test G) startet die Früherkennung zuerst die Note der Nachbarsaite (D3 statt A2) und korrigiert erst nach ca. 75 ms. Ohne Früherkennung war dieser Fall korrekt. Bei starkem Übersprechen sollte `early_detect` deshalb **aus** bleiben.

**Grenzen:** Alle Signale sind synthetisch. Echte Tonabnehmer, Akkorde, Slides und Handdämpfung sind nicht abgedeckt.

## 8. Nachprüfen

```sh
cd components/axon_core/test
gcc -O2 -I../include -o host_test host_test.c ../axon_core.c -lm
AX_NOEARLY=1 ./host_test | tail -1     # ohne Früherkennung
./host_test | tail -1                  # mit Früherkennung
AX_HR=2.5 AX_HQ=3 AX_SNAP=32 ./host_test | tail -1   # Parameter überschreiben
gcc -O2 -I../include -o scen_test scen_test.c ../axon_core.c -lm && ./scen_test
```

## 9. Dateien

* `axon_core.c`, `include/axon_core.h`: Implementierung und Struktur (`axon_string_t` enthält die Felder des Oberton-Pfads)
* `test/host_test.c`: Notenraster mit Latenz- und Genauigkeitsmessung (liefert Exit-Code für die CI)
* `test/scen_test.c`: Spielsituationen
