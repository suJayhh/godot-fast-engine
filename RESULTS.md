# Results on Windows

**Compared with official Godot 4.7.2, `c938a606` needs 30 to 49% less time to load two 3D games and 4 to 13% less time for a frame, and it draws the same pictures.** One thing got worse: the C# game needs 21% more memory at its peak while it loads. That's the engine in `main`; only documents were added after it.

## Final comparison (December 29, 2026)

Two 3D games, one written in GDScript and one in C#. Each number is the median of 3 runs. The two engines took turns, and nothing else was running.

| | GDScript game: official | Godot-fast | C# game: official | Godot-fast |
|---|---|---|---|---|
| Start and loading | 4.64 s | **2.35 s (−49%)** | 14.59 s | **9.12 s (−37%)** |
| The same with empty shader caches (first start) | 7.75 s | **4.51 s (−42%)** | 22.37 s | **15.65 s (−30%)** |
| Average frame | 5.12 ms | 4.45 ms (−13%) | 2.60 ms | 2.50 ms (−4%) |
| 99% of the frames are faster than | 9.50 ms | 8.23 ms (−13%) | 3.94 ms | 3.78 ms (−4%) |
| Slowest frame | 201 ms | 17 ms (−91%) | 6.4 ms | 4.4 ms (varies a lot) |
| Slowest frame with empty shader caches | 99 ms | 97 ms | 40 ms | 37 ms (varies a lot) |
| GPU time of a frame (1 run) | 5.06 ms | 4.62 ms (−9%) | 2.36 ms | 2.29 ms (−3%) |
| Memory, peak | 2,475 MiB | 2,052 MiB (−17%) | 3,652 MiB | **4,417 MiB (+21%, worse)** |
| Video memory, peak | 1,193 MiB | 945 MiB (−21%) | 1,709 MiB | 1,707 MiB |

- **PC:** Ryzen 7 9800X3D, RTX 3070 (driver 610.88), 32 GB, Windows 11. Vulkan, Forward+, 1920×1080.
- **Both engines were built from source** with the same compiler (MSVC 14.44) and options. "Official" is the unmodified 4.7.2 source, not the download from godotengine.org.
- Other games and PCs will give other numbers. The changes are in the engine and work for every game; nothing is tuned to these two.

## Does it still behave like official?

- **Engine tests with MSVC:** 1,402 of 1,402 pass, and 6 of 6 for GDScript.
- **Pictures:** test scenes for 2D, lamps, shadows, materials, fog, TAA, MSAA, SSAO, SSIL, SDFGI and reflection probes are identical with Vulkan and OpenGL, or differ by 1 of 255. With Direct3D 12, one test with many lamps isn't always the same, but official's own runs differ there too.
- **The C# game:** with time almost stopped, the pictures match too (at most 217 of 2,073,600 pixels differ visibly, by more than 2 of 255) when both engines draw the same number of objects. That number varies between runs with official as well.
- **Quitting:** official hung in all 4 runs of the GDScript game with empty shader caches, Godot-fast in none.

## What some of the changes do

Each one was measured alone, against the version before it, in small test scenes unless noted.

| Change | Commit | Effect |
|---|---|---|
| Keep pipelines when quality settings change | `f145b9c2` | Slowest frame of the GDScript game: 228 → 20 ms (official 208) |
| Small stack frame of the script interpreter (MSVC) | `f336685a` | Scripts can call 2,046 functions deep instead of 295 (official 1,869); loops, vectors and methods take 24 to 43% less time |
| Clear only the used part of the cluster buffers | `0ce1599d` | Frame −3 to −24%, most with few lamps |
| SSIL, SSAO, fog: skip work that is multiplied by 0 | `857b2238` | Frame with SSIL −12 to −26%; with SSAO outdoors −4 to −9% |
| No depth resolve with MSAA if nothing reads it | `c6b52a97` | Frame with MSAA 2x/4x/8x: −9/−9/−18% |
| Swap TAA's textures instead of copying them | `11843624` | Frame with TAA −8 to −12% |
| Read shadow maps without choosing a mipmap | `f825dea0` | Forward+ −6 to −17%, Mobile with lamps −16 to −21% |

`dcb44b2f` (sun shadows in Mobile), `b5fb3329` (compile error) and `3fd87e4b` (freed objects) fix problems from earlier changes in this fork.

## Known problems

- **Higher memory peak while loading.** In 6 more runs of the C# game with the version before (`ce6392d3`), every run with Godot-fast needed more than every run with official (median 4,303 instead of 3,208 MiB). It lasts about 4 seconds; afterwards the engine itself needs slightly less than official. About half comes from the allocator, which gives freed memory back after 4 seconds. A delay of 0.2 seconds lowered the peak to 4,015 MiB, but what it costs in speed isn't measured.
- **One slow frame without an explanation:** 118 ms in one of three runs of the C# game with empty shader caches. Official's slowest was 41 ms.
- **Not tested here:** other graphics cards, macOS, Android and the web.
