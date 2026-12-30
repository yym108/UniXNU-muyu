# GopFramebuffer

UEFI GOP framebuffer and MobileFramebuffer integration.

CPU and GPU scanout are supported. With `vsync=<Hz>`, a work-loop timer sends the MobileFramebuffer vsync message to the compositor.

On muyu, `vsync-fixed=1` makes the advertised minimum and maximum intervals equal and defaults idle DFPS to off. An explicit `auto-dfps` takes precedence. The macOS Metal addon handles `ca-triple-buffer=1` inside WindowServer. Check its log for `CA_FORCE_TRIPLE_BUFFERED_LATENCY set`. In `kern.unixnu_display` compare deltas of accepted validations, rejected requests and gaps >=33 or >=100 ms between accepted validations with direct presents. Idle time also contributes gaps. Validation-to-flip time includes fence waits. The peak validated depth is cumulative since boot.

Swaps carry one full-screen surface: 8-bit BGRA, plain or in the one-plane compressed spelling, or half-float RGBA. With `dpu-scanout=2` the display pipes fetch an 8-bit surface themselves. A half-float surface cannot be fetched: the GPU client converts it into the scanout memory (`fb-gpu=1`), or the CPU does when no client takes it. `fb-half=2` reads half-float values as already encoded. A render server that takes the device for a virtual machine presents half float. `native_legacy_formats` counts the swaps of each format, the swaps refused for their format and the frames on each path.

On muyu, append ` hc=1` to a `dpu-scanout=2` command line to opt into the DMA cursor. The separator and argument use five bytes. `hc=0` disables it. The second layer requires the 3200×2136 dual-mixer backend and a working ShengUfs mapping. It accepts unscaled, linear BGRA up to 512×512. DP scanout also uses DMA0 and takes priority. `uke-dp-ext-buffers` is optional. The driver copies cursor pixels into alternating halves of a 2 MiB mapping and flushes the written range. Read `cursor_updates`, `cursor_only_flips`, `cursor_fallbacks` and `cursor_errors` in `kern.unixnu_display`. Updates and cursor-only flips count submissions, including hides that change hardware state. Run `python3 Test/check-scaled-swap.py` for simulated cursor and desktop swaps.

Direct display keeps the first successful GPU fence snapshot for each swap. Busy or unavailable queries retry after 200 microseconds. Reaching 250 milliseconds records a slow wait; the current frame stays on screen until the target completes or the display family cancels the swap. Cancellation clears the pending fence timer and snapshot.

With IRQ watches enabled the 12 ms watchdog rechecks the same target without dropping a pending watch. `fence_wait` counts starts, while `watch_wake` and `watch_timeout` count callbacks. A 16 ms producer can produce both a timeout and a wake. In `kern.unixnu_display`, `timeout_pending` and `timeout_ready` classify known results at the watchdog recheck; unknown queries contribute to neither. A ready result alone does not distinguish a lost IRQ from a delayed work loop. `surface_fallback` counts snapshots requiring the conservative global fence.

Run the fence-wait regression check with `python3 Test/check-fence-wait.py`. It compiles the display's fence-wait, callback and cancellation methods against a simulated GPU with AddressSanitizer and UndefinedBehaviorSanitizer.

On macOS the first accepted swap hands the panel over: the kernel's progress meter is stopped, then its console is paused. The meter is the bar the kernel draws low on the screen from the moment it takes the display; left running, its timer keeps drawing into the boot framebuffer for about 24 minutes, and a blank frame in that time (the display asleep) shows the pieces drawn after it. `sysctl kern.progressmeterenable` reads 0 once the compositor has the panel. Run the check with `python3 Test/check-console-handoff.py`.

Build and interface details: [documentation](https://unixnu.com/drivers/gop-framebuffer). Component sources and dependencies: [catalog](https://unixnu.com/reference/components).

## Paired swap diagnostics

In `kern.unixnu_display`, compare `deferred` with `resumed` after a burst of cursor movement. A priority swap may displace a confirmed frame. The driver keeps its timestamp until it returns to the queue head. Cancellation clears these records. `adopted` counts family heads decoded without a validation record. `unchanged` counts no-op completions. `retiring` and `retired` count calls into the family and returns from completion. `pending` describes only the DPU flush.

The last validation failure retains its masks, options, drop word and accepted count at rejection. For `reject=10`, `reject_detail` identifies masks (1), options or drop word (2), dimensions (3), a surface with an empty update (4), surface class (5), or a non-null surface on blank (6). Capacity failures use 11. The latest decoded masks can change independently.

Paired mode tracks 32 swaps. On 26C5035r a validated swap can still be waiting in the pre-submit queue. When the pending queue drains or a new request needs space, the driver checks both family queues, the current swap and outstanding driver work under the work-loop gate. `validation_pruned` counts abandoned records reclaimed by those checks or by a new swap ID at a recycled address. Compare its delta with `validated_max` and `rejected` during sustained scrolling. The peak includes records awaiting cleanup.

Cursor-only motion queries the wired source surface. Hides need no producer wait. Two changed surfaces or an unavailable source key use both GPU rings. `cursor_watch_timeout` counts watchdog rechecks on upper-only producer waits.

## Frame diagnostics

`gpu-trace=1` records display arrival, fence and latch in the kernel GPU ring. Repeated pending display queries are coalesced. See [GPU frame diagnostics](https://unixnu.com/porting/gpu-diagnostics) for fields and decoding.

Display traces obtain physical addresses from prepared direct-display slots. Validation records use address zero until a slot is mapped; the flip record supplies the mapped address. Observers do not prepare memory or query unwired descriptors.

The macOS display attributes, the timing and color elements and the hot plug state follow the display driver of [macOS-DroidVM](https://github.com/Droid-VM/macOS-DroidVM), the DroidVM port booted with UniXNU.
