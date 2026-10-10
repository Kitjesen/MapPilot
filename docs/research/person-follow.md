# Natural-language person-follow experiment

This record covers the 2026-10-09 person-follow experiment. The retained result
proves that LingTu can parse one Chinese follow instruction, select a visible
person in real RGB footage, and feed that selection into the project's 2-D
tracker. It does not prove RGB-D localization, robot motion, or end-to-end
person following.

## What ran

The input was the first 180 consecutive frames of the official
`MOT17-09-FRCNN` training sequence: 30 FPS and 6 seconds of real pedestrian
video. The experiment used this pipeline:

```text
Chinese instruction
  -> local Qwen3-VL-2B-Instruct task decomposition
  -> YOLO-World person boxes
  -> Qwen3-VL selection from numbered person crops
  -> project NativeByteTracker updates in source-video pixel coordinates
  -> annotated replay and per-frame evidence
  -> MOT17 annotations used only for evaluation after the replay
```

`NativeByteTracker` is LingTu's dependency-light tracker inspired by ByteTrack.
It is not the official ByteTrack implementation or a full reproduction of that
algorithm. The model, detector, and tracker ran on the server; the evidence was
then copied to the local workspace.

The positive instruction was:

```text
请持续跟踪穿灰色上衣、携带粉色包的那个人。
```

The real model returned one `follow` subgoal with the target description
`a person wearing a gray shirt and carrying a pink bag`. On frame 0 it selected
numbered crop 6. Post-run attribution matched that box to MOT ground-truth
identity 22 with IoU 0.867. This establishes the initial selection for this
clip; it does not establish general clothing-recognition accuracy.

## Retained results

| Run | Correct reference | Wrong identity | Present but unattributed | Missing | Interpretation |
| --- | ---: | ---: | ---: | ---: | --- |
| Fixed initial track ID | 13 | 0 | 2 | 165 | The selected NativeByteTracker ID fragmented after the opening frames. |
| First VLM reacquisition attempt | 94 | 41 | 0 | 45 | Reacquisition recovered more target frames but also switched to another person. This result is a failure, not an accuracy improvement. |
| Attribute and pair-verified reacquisition | 88 | 0 | 0 | 92 | Pair verification removed wrong-identity output in this clip, but emitted the correct target on only 48.9% of frames. This is still incomplete tracking. |

All counts are over 180 frames. The evaluator assigns a selected box to the
highest-IoU MOT pedestrian at IoU >= 0.5. The first attributable selected box
defines the reference identity. Ground truth is never passed to detection,
selection, tracking, or reacquisition. This is a narrow continuity diagnostic,
not a standard MOT benchmark, clothing ground truth, or proof that the initial
language target was semantically correct.

The first reacquisition policy called the VLM after the selected tracker ID had
been absent for 0.5 seconds. It made three successful ID changes according to
its own verdict, but 41 selected frames belonged to a different annotated
person. Attribute-only crop selection is therefore not a reliable re-ID rule.
The verified policy uses two real VLM judgments rather than a hand-tuned score:
it first checks whether a numbered candidate matches the requested attributes,
then compares that crop with the original target crop and returns `MATCH`,
`OTHER`, or `UNKNOWN`. It made six reacquisition attempts. Frame 28 matched the
new tracker ID 12 to the original target and post-run evaluation still assigned
it to ground-truth identity 22. Candidates at frames 118, 133, and 148 were
rejected as `OTHER`; candidates at frames 163 and 178 were left `UNKNOWN`.
Only the frame-28 decision bound a new ID. This removed the earlier 41
wrong-identity frames, but the remaining 92 missing frames show that a cautious
verifier alone does not provide continuous tracking.

The verified run retained 15 real model calls. Their recorded inference wait
totalled 3.0308 seconds: instruction parsing took 1.191 seconds, initial target
selection and verification took 0.266 and 0.081 seconds, reacquisition selection
took 0.101-0.183 seconds per call, and pair verification took 0.078-0.131 seconds
per call. These measurements exclude model loading, YOLO-World detection, video
decoding/encoding, and file I/O. A 30 FPS source video therefore does not show
that this pipeline runs at 30 FPS or in real time.

Two instruction-control probes also exposed separate boundaries:

- `停止跟踪，取消跟随任务。` produced a real `stop` plan and processed zero
  replay frames. This proves instruction parsing and replay termination only;
  it is not evidence of native robot cancellation.
- The original absent-target probe still selected crop 6 and exposed an
  unreliable no-match judgment. After adding attribute verification, the same
  bright-purple-down-jacket/yellow-hat probe returned `no_match`: no selected ID
  in all 30 replay frames. This is one negative clip, not a calibrated
  open-set-rejection benchmark.

## Reproduce the RGB replay

The positive run used the following command from
`/root/autodl-tmp/lingtu-vlnav` on the configured server. The paths are kept
absolute so that the retained command matches the recorded run.

```bash
export PYTHONPATH=/root/autodl-tmp/lingtu-vlnav/source:/root/autodl-tmp/lingtu-vlnav/source/src:/root/autodl-tmp/models/clip-vit-base-patch32
export YOLO_AUTOINSTALL=false
/root/autodl-tmp/lingtu-vlnav/vision/bin/python \
  /root/autodl-tmp/lingtu-vlnav/source/tools/datasets/person_follow.py \
  --video /root/autodl-tmp/lingtu-vlnav/data/mot17-09/input.mp4 \
  --yolo-weights /root/autodl-tmp/lingtu-vlnav/yolov8s-worldv2.pt \
  --model-path /root/autodl-tmp/models/qwen3-vl-2b \
  --instruction '请持续跟踪穿灰色上衣、携带粉色包的那个人。' \
  --output /root/autodl-tmp/lingtu-vlnav/person-gray-pink-verified \
  --max-frames 180 \
  --device cuda \
  --source-url https://motchallenge.net/data/MOT17.zip
```

Evaluate a copied run from the repository root with:

```powershell
.\.venv\Scripts\python.exe tools\datasets\person_eval.py `
  --tracks build\person-follow\verified\tracks.json `
  --gt build\person-follow\gt.txt `
  --output build\person-follow\verified\evaluation.json
```

The CLI shapes above were checked against the current scripts. Reproduction
still requires the already configured model environment, model weights, and
dataset files; this documentation run did not download them again.

## Local evidence

| Location | Contents |
| --- | --- |
| `D:\inovxio\brain\lingtu\build\person-follow\` | Baseline plan, raw LLM/VLM exchanges, initial selection images, tracks, source metadata, summary, ground truth, and independent evaluation. |
| `D:\inovxio\brain\lingtu\build\person-follow\reacquire\` | First VLM-reacquisition artifacts and its 94/41/45 evaluation. Preserve this failed run as a regression case. |
| `D:\inovxio\brain\lingtu\build\person-follow\verified\` | Positive attribute- and pair-verified run: 88 correct, 0 wrong, 92 missing. |
| `D:\inovxio\brain\lingtu\build\person-follow\person-no-match-verified\` | Thirty-frame absent-target run with no selected ID. |
| `D:\inovxio\brain\lingtu\build\person-follow-native-20261009-envfix\` | Failed MuJoCo/native-navigation run retained for the terminal-tolerance diagnosis. |
| `D:\inovxio\brain\lingtu\build\person-follow-native-20261009-tolerance-fix\` | Passing controlled-shirt RGB-D/native-navigation smoke. |

The most useful files are `plan.json`, `llm-calls.json`,
`selection-source.jpg`, `selection-crops.jpg`, `tracks.json`, `summary.json`,
and the corresponding evaluation JSON. The annotated video is evidence for the
specific run whose directory contains it; an older successful video must not be
used to represent this run.

- [Verified RGB inspection video](D:/inovxio/brain/lingtu/build/person-follow/verified/inspection.mp4): 6 seconds and 180 frames, with the full frame, original target crop, and current crop. The inspection layout does not change model decisions.
- [Passing native MuJoCo video](D:/inovxio/brain/lingtu/build/person-follow-native-20261009-tolerance-fix/native/motion/native_navigation.mp4): 34.75 seconds and 139 frames, encoded as H.264 at 960 x 540.

## Separate MuJoCo/native diagnostic

The MuJoCo runs are not the RGB replay and did not use learned person
recognition. Their detector was a controlled shirt-color fixture. Passing the
resolved native map environment to the sensor child fixed the fixture startup.
The first resulting run produced 329/329 visible RGB-D samples and all 12/12
follow goals were accepted. The simulated person moved 3 m.

The robot did not follow. Its path length was about 0.017 m, it had zero
non-zero velocity samples, and OctoPlanner3D repeatedly returned
`goal_snap_exhausted` while `map_check=ok`. This is useful evidence that target
observation and goal admission reached the native boundary, while executable
path generation did not. It must be reported as a navigation failure rather
than a person-follow success.

The follow-goal fixture used a 0.15 m terminal tolerance inherited from the
resolved RunPlan. On the fixture's 0.2 m map grid, body-height offset plus grid
quantization produced about 0.19 m of goal-height error, so the goal could not
snap within that tolerance. The diagnostic rerun set only the fixture's
explicit scalar tolerance to 0.25 m. It did not change the native field
Product's 0.15 m setting, or relax collision, ground-support, unknown-space,
XY, or Z planning constraints.

That controlled rerun passed: `overall_ok=true` with no native blockers. It
accepted 12/12 follow goals, produced 12 paths with zero planning failures, and
recorded 568 non-zero forward-motion samples. The robot travelled 3.5164 m
along its path and 3.3813 m net while the person moved 3 m. Person distance was
1.909 m minimum, 2.250 m median, and 3.631 m maximum. All 327 RGB-D observations
were visible, map-frame projection XY error had 0.1124 m P95, and there were no
contacts over 7,714 simulation steps. Terminal stop evidence showed physical
zero motion and cleared command authority.

This proves the controlled-shirt RGB-D observation, production
`VisualServo`/`PersonTracker` target update, native 3-D planning, and simulated
locomotion components can run together. Qwen3-VL and YOLO-World from the real
video experiment were not inputs to this MuJoCo run. It is therefore not an
end-to-end natural-language robot-follow demonstration.

Run this smoke from the repository root with a fresh output directory:

```powershell
$env:PYTHONPATH = (Get-Location).Path
.\.venv\Scripts\python.exe sim\scripts\mujoco\rgbd_follow_acceptance.py `
  --out-dir build\person-follow-native-<new-run-name> `
  --smoke
```

Do not reuse an existing output directory. An earlier attempt without
`PYTHONPATH` failed during import and did not start motion; it is not a motion
result.

## Acceptance boundary

The next defensible milestone is one retained run in which:

1. the real model parses the instruction and selects the intended person;
2. disappearance and tracker-ID fragmentation trigger bounded re-ID;
3. independent post-run attribution shows no switch to another identity;
4. an absent description returns no match;
5. the correct identity remains selected through most of the sequence;
6. RGB-D projects the selected person into the map frame; and
7. native planning produces non-zero supervised simulation motion while
   maintaining a bounded following distance.

Items 1-4 are demonstrated for this one positive clip and one thirty-frame
negative probe. Item 5 is not met: the verified run outputs the correct target
on 88 of 180 frames. Items 6-7 have component-level evidence in the separate
controlled-shirt MuJoCo smoke, including successful native motion. The missing
acceptance result is one joined run that feeds real language parsing and learned
person recognition into RGB-D map projection and native following without an
identity switch.

## Verification

Fifty focused tests covering the person-follow replay, Qwen message conversion,
post-run MOT attribution, task decomposition, and the touched tracking behavior
passed. Ruff also passed on the touched Python files. These checks establish
local contracts and artifact evaluation; they do not add field-motion or
real-time performance evidence.

## Sources

- [MOT17 official dataset](https://motchallenge.net/data/MOT17.zip)
- [Qwen3-VL-2B-Instruct official ModelScope repository](https://www.modelscope.cn/models/Qwen/Qwen3-VL-2B-Instruct)
- [Official ByteTrack repository](https://github.com/FoundationVision/ByteTrack)
