"""
voice_unlock.py - Neural Calibrator AI twist (runs on the laptop, per the MS3 brief).

The web page shows a riddle. The player says the answer into the arm's MAX9814 mic.
This script:
  1. asks the Pico W to record 3 s of audio           (GET /record)
  2. waits until the recording is ready                 (GET /state -> rec.state == "ready")
  3. downloads it                                       (GET /audio.wav, 16 kHz, 16-bit, mono)
  4. runs offline speech recognition (Vosk, pre-trained English model) restricted to
     the answer word, so it only has to decide "answer word" vs "something else"
  5. decides CORRECT / WRONG / UNCLEAR / NO_SPEECH and (optionally) reports it to the
     Pico, which moves the state machine LOCKED -> WELCOME on CORRECT.

Speaker check (only the registered voice can unlock):
  A second pre-trained Vosk model (vosk-model-spk-0.4) turns each recording into a
  128-number "voiceprint" (x-vector). --enroll records the owner a few times and saves
  the average voiceprint to voiceprint.json. Afterwards a CORRECT word only unlocks if
  the voice is close enough to that voiceprint (cosine similarity >= threshold);
  otherwise the result is STRANGER ("voice not recognised").

Edge cases handled (MS3 asks for this):
  - silence / nobody spoke          -> NO_SPEECH  (energy check before recognition)
  - mumbling / low model confidence  -> UNCLEAR   (ask the player to repeat)
  - a different word                 -> WRONG
  - right word, someone else's voice -> STRANGER
  - right word, too short to identify the speaker -> UNCLEAR
  - Pico not reachable / recording never finishes -> retried, then a clear error

Setup (once):
  pip install -r requirements.txt
  Download "vosk-model-small-en-us-0.15" from https://alphacephei.com/vosk/models
  and unzip it next to this script (folder name: vosk-model-small-en-us-0.15).
  Download "vosk-model-spk-0.4" from the same page and unzip it next to this script.
  Record the owner's voiceprint (5 times, same mic as the game):
    python voice_unlock.py --enroll 5
  or from saved recordings (wav, or mp3/m4a/ogg if ffmpeg is installed):
    python voice_unlock.py --enroll-files my_voice_folder

Run (laptop connected to the Pico's "NeuralCalibrator" Wi-Fi):
  python voice_unlock.py                      # one attempt, Pico mic, answer "echo"
  python voice_unlock.py --answer clock --loop
  python voice_unlock.py --source laptop      # test with the laptop mic instead
  python voice_unlock.py --wav test.wav       # test on a saved recording
  python voice_unlock.py --report             # also send the result to the Pico
  python voice_unlock.py --watch              # MS3 demo: listen whenever the Pico is LOCKED
  python voice_unlock.py --no-speaker         # accept any voice (skip the speaker check)
"""

import argparse                         # command-line options
import os                               # file paths
import io                               # in-memory files for WAV data
import json                             # grammar for Vosk and its results
import sys                              # exit code
import time                             # sleep and timeouts
import wave                             # read and write WAV files

import numpy as np                      # audio sample maths
import requests                         # HTTP client

SAMPLE_RATE = 16000          # the Pico records at 16 kHz; Vosk models expect 16 kHz too
RECORD_SECONDS = 3           # matches REC_SECONDS in web_control.c
HTTP_TIMEOUT = 3.0           # seconds per request
HTTP_RETRIES = 3             # tries per request before giving up
READY_TIMEOUT = 8.0          # max wait for the Pico to finish recording

# Decision thresholds (tune on the real mic, print with --verbose)
SILENCE_RMS = 300            # 16-bit RMS below this = nobody spoke
MIN_CONFIDENCE = 0.60        # Vosk word confidence needed to accept the answer

DEFAULT_SPK_THRESHOLD = 0.55  # used if enrolment could not suggest one (tune with --verbose)
MIN_SPK_FRAMES = 20          # voiceprint needs ~0.2 s of speech to mean anything

CORRECT, WRONG, UNCLEAR, NO_SPEECH = "correct", "wrong", "unclear", "no_speech"  # the four possible results
STRANGER = "stranger"        # right word, wrong voice


# ---------------------------------------------------------------- Pico communication
def http_get(url, **kw):                # kw = extra options passed to requests.get
    """GET with retries, so one dropped Wi-Fi packet doesn't fail the whole attempt."""
    last = None                         # last error seen
    for attempt in range(1, HTTP_RETRIES + 1):          # try a few times
        try:                            # the request may fail
            r = requests.get(url, timeout=kw.get("timeout", HTTP_TIMEOUT), **{k: v for k, v in kw.items() if k != "timeout"})  # send it
            r.raise_for_status()        # treat HTTP errors (404...) as failures
            return r                    # success
        except requests.RequestException as e:          # timeout, no connection, HTTP error...
            last = e                    # remember it for the message
            time.sleep(0.3 * attempt)   # wait a bit longer after each failure
    raise ConnectionError(f"Pico not reachable at {url}: {last}")       # all tries failed


def record_on_pico(pico):               # pico = base address, e.g. http://192.168.4.1
    """Ask the Pico to record, wait until it's ready, return the WAV bytes."""
    before = http_get(f"{pico}/state").json()           # state before recording
    if not before.get("mic", {}).get("ok", False):      # did the mic start?
        raise RuntimeError("Pico reports the microphone is not working (mic.ok = false)")  # no point in recording
    old_id = before.get("rec", {}).get("id")            # id of the previous recording

    http_get(f"{pico}/record")          # start recording
    print(f"Recording {RECORD_SECONDS} s on the arm's mic... speak now")  # tell the player

    deadline = time.time() + READY_TIMEOUT              # when to give up
    while time.time() < deadline:       # poll until then
        rec = http_get(f"{pico}/state").json().get("rec", {})           # current recording status
        if rec.get("state") == "ready" and rec.get("id") != old_id:     # finished, and it's a new one
            return http_get(f"{pico}/audio.wav", params={"id": rec["id"]}, timeout=12.0).content  # 96 KB: give it time
        time.sleep(0.2)                 # wait before asking again
    raise TimeoutError("Pico did not finish the recording in time")     # took too long


def record_on_laptop():                 # used by --source laptop
    """Fallback for testing at home: record from the laptop's own mic."""
    import sounddevice as sd  # only needed for this mode

    print(f"Recording {RECORD_SECONDS} s on the laptop mic... speak now")  # tell the player
    audio = sd.rec(RECORD_SECONDS * SAMPLE_RATE, samplerate=SAMPLE_RATE,  # start recording in the background
                   channels=1, dtype="int16")           # 16-bit mono, like the Pico
    sd.wait()                           # wait until it has finished
    buf = io.BytesIO()                  # WAV file in memory
    with wave.open(buf, "wb") as w:     # write a WAV into it
        w.setnchannels(1)               # mono
        w.setsampwidth(2)               # 2 bytes = 16 bits per sample
        w.setframerate(SAMPLE_RATE)     # 16 kHz
        w.writeframes(audio.tobytes())  # the samples
    return buf.getvalue()               # the whole file as bytes


def report_to_pico(pico, result):       # result = one of the four result strings
    """Tell the Pico the result. Needs a /unlock endpoint in web_control.c (Person 3)."""
    try:                                # reporting is optional: don't crash
        http_get(f"{pico}/unlock", params={"result": result})           # send the result
        print(f"Reported '{result}' to the Pico")       # confirm it
    except ConnectionError as e:        # all retries failed
        print(f"Could not report to the Pico ({e}). Is /unlock implemented yet?")  # warn and carry on


# ---------------------------------------------------------------- recognition
def load_wav(wav_bytes):                # wav_bytes = a whole WAV file
    """Return int16 samples, checking the format is what Vosk needs."""
    with wave.open(io.BytesIO(wav_bytes), "rb") as w:   # open it from memory
        if w.getnchannels() != 1 or w.getsampwidth() != 2:              # must be 16-bit mono
            raise ValueError("expected 16-bit mono WAV")                # reject anything else
        if w.getframerate() != SAMPLE_RATE:             # must be 16 kHz
            raise ValueError(f"expected {SAMPLE_RATE} Hz, got {w.getframerate()} Hz")  # reject anything else
        return np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16)  # bytes -> int16 array


def find_dir(path):                     # look in the current folder, then next to this script
    here = os.path.dirname(os.path.abspath(__file__))
    for cand in (path, os.path.join(here, path)):
        if os.path.isdir(cand):
            return cand
    return path


def load_spk_model(path):               # speaker (voiceprint) model
    from vosk import SpkModel
    path = find_dir(path)
    try:
        return SpkModel(path)
    except Exception as e:
        sys.exit(f"Could not load the speaker model from '{path}': {e}\n"
                 "Download vosk-model-spk-0.4 and unzip it next to this script, or run with --no-speaker.")


def cosine(a, b):                       # similarity of two voiceprints, -1..1 (1 = identical)
    a, b = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
    return float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-12))


def load_voiceprint(path):              # returns (vector, threshold) or None
    if not os.path.isfile(path):
        return None
    with open(path) as f:
        vp = json.load(f)
    return np.asarray(vp["vector"]), float(vp.get("threshold", DEFAULT_SPK_THRESHOLD))


def load_model(path):                   # path = folder of the Vosk model
    from vosk import Model, SetLogLevel                 # imported only when recognition is needed

    SetLogLevel(-1)  # hide Kaldi's start-up log
    path = find_dir(path)
    try:                                # the folder may be missing
        return Model(path)              # load the model
    except Exception as e:              # any loading problem
        sys.exit(f"Could not load the Vosk model from '{path}': {e}\n"  # explain it and quit...
                 "Download vosk-model-small-en-us-0.15 and unzip it next to this script.")  # ...saying how to fix it


def recognise(model, samples, answer, spk_model=None):  # answer = the word we hope to hear
    """Return (heard_text, confidence_of_answer_word or 0, voiceprint or None)."""
    from vosk import KaldiRecognizer    # the recogniser class

    # Grammar mode: the recogniser may only output the answer word or [unk].
    # This makes a tiny vocabulary problem: much more reliable than free speech,
    # especially with accents and a cheap mic.
    rec = KaldiRecognizer(model, SAMPLE_RATE, json.dumps([answer, "[unk]"]))  # only two possible outputs
    rec.SetWords(True)                  # also report a confidence per word
    # Feed the audio in 0.25 s chunks. Vosk splits it into utterances at pauses and
    # gives each one its own result (and voiceprint), so collect them all.
    data = samples.tobytes()
    outs = []
    for i in range(0, len(data), 8000):
        if rec.AcceptWaveform(data[i:i + 8000]):
            outs.append(json.loads(rec.Result()))
    outs.append(json.loads(rec.FinalResult()))

    best = 0.0                          # best confidence so far
    texts = []
    spk, spk_frames = None, 0
    for out in outs:
        if out.get("text"):
            texts.append(out["text"])
        for w in out.get("result", []): # every word it heard
            if w.get("word") == answer: # is it the answer?
                best = max(best, float(w.get("conf", 0.0)))             # keep the highest confidence
    # Voiceprint: Vosk gives none in grammar mode, so a second, free-speech recogniser
    # listens to the same audio only to measure WHO is speaking (its words are ignored).
    if spk_model is not None:
        srec = KaldiRecognizer(model, SAMPLE_RATE, spk_model)
        souts = []
        for i in range(0, len(data), 8000):
            if srec.AcceptWaveform(data[i:i + 8000]):
                souts.append(json.loads(srec.Result()))
        souts.append(json.loads(srec.FinalResult()))
        for out in souts:
            if "spk" in out and out.get("spk_frames", 0) > spk_frames:  # keep the longest voiceprint
                spk, spk_frames = out["spk"], out["spk_frames"]
    recognise.spk_frames = spk_frames   # for the messages below
    xvec = spk if spk_frames >= MIN_SPK_FRAMES else None              # too little speech = no voiceprint
    return " ".join(texts), best, xvec  # text heard, confidence, voiceprint


def decide(model, wav_bytes, answer, verbose=False, spk_model=None, voiceprint=None):  # returns (result, text heard, confidence)
    samples = load_wav(wav_bytes)       # WAV -> samples
    # Remove any DC offset left in the recording, then measure loudness.
    centred = samples.astype(np.float64) - samples.mean()               # centre the samples on 0
    rms = float(np.sqrt(np.mean(centred ** 2))) if len(centred) else 0.0  # loudness (0 if empty)
    if verbose:                         # debug output wanted?
        print(f"  audio RMS = {rms:.0f} (silence below {SILENCE_RMS})")  # show the loudness
    if rms < SILENCE_RMS:               # too quiet
        return NO_SPEECH, "", 0.0       # nobody spoke

    text, conf, xvec = recognise(model, samples, answer, spk_model)     # run the speech recognition
    if verbose:                         # debug output wanted?
        print(f"  heard = '{text}', confidence for '{answer}' = {conf:.2f}")  # show what was heard

    if conf >= MIN_CONFIDENCE:          # sure enough it is the right word
        if voiceprint is None:          # speaker check off
            return CORRECT, text, conf
        if xvec is None:                # too short to tell who spoke
            if verbose:
                print("  too little speech for a voiceprint")
            return UNCLEAR, text, conf
        ref, threshold = voiceprint
        sim = cosine(xvec, ref)
        if verbose:
            print(f"  voice similarity = {sim:.2f} (needs {threshold:.2f})")
        return (CORRECT if sim >= threshold else STRANGER), text, conf
    if conf > 0:                     # model thinks it might be the answer, but isn't sure
        return UNCLEAR, text, conf      # ask the player to repeat
    if not text.replace("[unk]", "").strip() and "[unk]" not in text:
        return UNCLEAR, text, conf      # loud but no words at all = noise (servo buzz, bump)
    return WRONG, text, conf         # loud enough, but only other words ([unk]) were heard


MESSAGES = {                            # text shown for each result
    CORRECT:   "Correct! Interface unlocked.",          # right word, heard clearly
    WRONG:     "Wrong answer. Try again.",              # a different word
    UNCLEAR:   "Didn't catch that clearly. Please say it again.",       # maybe the right word, not sure
    NO_SPEECH: "No speech heard. Speak closer to the microphone.",      # too quiet
    STRANGER:  "Voice not recognised. Only the registered calibrator can unlock.",  # someone else
}                                       # end of messages


# ---------------------------------------------------------------- audio files
def load_any_audio(path):
    """Any audio file -> int16 mono 16 kHz samples. WAV is read directly (any rate,
    mono/stereo, 8/16/24/32-bit); other formats (mp3, m4a, ogg, opus...) need ffmpeg."""
    import subprocess
    if path.lower().endswith(".wav"):
        with wave.open(path, "rb") as w:
            ch, width, rate = w.getnchannels(), w.getsampwidth(), w.getframerate()
            raw = w.readframes(w.getnframes())
        if width == 1:
            x = (np.frombuffer(raw, np.uint8).astype(np.float64) - 128) * 256
        elif width == 2:
            x = np.frombuffer(raw, np.int16).astype(np.float64)
        elif width == 3:
            b = np.frombuffer(raw, np.uint8).reshape(-1, 3)
            x = ((b[:, 0].astype(np.int32) | (b[:, 1].astype(np.int32) << 8) | (b[:, 2].astype(np.int32) << 16)) << 8 >> 16).astype(np.float64)
        else:
            x = np.frombuffer(raw, np.int32).astype(np.float64) / 65536
        x = x.reshape(-1, ch).mean(axis=1)              # stereo -> mono
        if rate != SAMPLE_RATE:                         # resample (linear is fine for speech)
            n = int(len(x) * SAMPLE_RATE / rate)
            x = np.interp(np.linspace(0, len(x) - 1, n), np.arange(len(x)), x)
        return np.clip(x, -32768, 32767).astype(np.int16)
    try:
        out = subprocess.run(["ffmpeg", "-loglevel", "error", "-i", path, "-ar", str(SAMPLE_RATE),
                              "-ac", "1", "-f", "s16le", "-"], capture_output=True, check=True).stdout
    except FileNotFoundError:
        raise ValueError(f"{path}: not a .wav and ffmpeg is not installed (convert it to .wav first)")
    except subprocess.CalledProcessError as e:
        raise ValueError(f"{path}: ffmpeg could not read it ({e.stderr.decode(errors='ignore').strip()[:120]})")
    return np.frombuffer(out, np.int16)


def enroll_from_files(args, model, spk_model, answer):
    """Voiceprint from saved recordings of the owner instead of live recordings."""
    paths = []
    for p in args.enroll_files:         # files, or folders of files
        if os.path.isdir(p):
            paths += [os.path.join(p, f) for f in sorted(os.listdir(p))
                      if f.lower().endswith((".wav", ".mp3", ".m4a", ".ogg", ".opus", ".aac", ".flac"))]
        else:
            paths.append(p)
    vecs = []
    for p in paths:
        try:
            samples = load_any_audio(p)
        except (ValueError, wave.Error) as e:
            print(f"  skip {p}: {e}")
            continue
        text, conf, xvec = recognise(model, samples, answer, spk_model)
        if xvec is None:
            print(f"  skip {p}: too little speech ({getattr(recognise, 'spk_frames', 0)} frames)")
            continue
        vecs.append(np.asarray(xvec))
        print(f"  ok {os.path.basename(p)} (heard '{text}')")
    if len(vecs) < 2:
        sys.exit("Need at least 2 usable recordings of the owner.")
    return save_voiceprint(args, vecs, answer)


# ---------------------------------------------------------------- enrolment
def get_recording(args):                # one recording from the chosen source
    if args.wav:
        with open(args.wav, "rb") as f:
            return f.read()
    return record_on_laptop() if args.source == "laptop" else record_on_pico(args.pico)


def enroll(args, model, spk_model, answer):
    """Record the owner N times, average the voiceprints, save them with a threshold."""
    print(f"Enrolment: say '{answer}' (or 'my answer is {answer}') {args.enroll} times, "
          "at the distance you will use in the game.")
    vecs = []
    while len(vecs) < args.enroll:
        input(f"[{len(vecs) + 1}/{args.enroll}] press Enter, then speak... ")
        try:
            samples = load_wav(get_recording(args))
        except (ConnectionError, TimeoutError, RuntimeError, ValueError) as e:
            print(f"  error: {e} - again")
            continue
        text, conf, xvec = recognise(model, samples, answer, spk_model)
        if xvec is None:
            n = getattr(recognise, "spk_frames", 0)
            if n == 0:
                print(f"  heard '{text}' but it was too short to measure your voice - say the whole phrase 'my answer is {answer}', again")
            else:
                print(f"  heard '{text}' but only {n} frames of speech - say 'my answer is echo', again")
            continue
        vecs.append(np.asarray(xvec))
        print(f"  ok (heard '{text}')")

    return save_voiceprint(args, vecs, answer)


def save_voiceprint(args, vecs, answer):
    mean = np.mean(vecs, axis=0)
    # How close is each recording to the average of the OTHER ones? That is how close
    # the owner will score in the game; set the threshold a margin below the worst one.
    loo = [cosine(v, np.mean([w for j, w in enumerate(vecs) if j != i], axis=0)) for i, v in enumerate(vecs)]
    threshold = max(0.35, min(loo) - 0.10)
    with open(args.voiceprint, "w") as f:
        json.dump({"answer": answer, "samples": len(vecs), "threshold": round(threshold, 3),
                   "owner_scores": [round(s, 3) for s in loo], "vector": mean.tolist()}, f)
    print(f"Saved {args.voiceprint}. Owner scores {min(loo):.2f}..{max(loo):.2f}, threshold {threshold:.2f}.")
    print("Test it: run with --verbose, then let someone else say the word - they should get STRANGER.")
    return 0


# ---------------------------------------------------------------- main
def main():                             # returns the exit code: 0 correct, 1 not, 2 error
    ap = argparse.ArgumentParser(description="Neural Calibrator voice unlock (laptop AI)")  # command-line parser
    ap.add_argument("--pico", default="http://192.168.4.1", help="Pico W web address")  # where the Pico is
    ap.add_argument("--answer", default="echo", help="riddle answer (one word)")  # the answer word
    ap.add_argument("--model", default="vosk-model-small-en-us-0.15", help="Vosk model folder")  # where the model is
    ap.add_argument("--source", choices=["pico", "laptop"], default="pico")  # which mic to use
    ap.add_argument("--wav", help="recognise this WAV file instead of recording")  # skip recording
    ap.add_argument("--loop", action="store_true", help="keep trying until correct")  # repeat until solved
    ap.add_argument("--report", action="store_true", help="send the result to the Pico")  # tell the Pico
    ap.add_argument("--spk-model", default="vosk-model-spk-0.4", help="Vosk speaker model folder")
    ap.add_argument("--voiceprint", default="voiceprint.json", help="saved owner voiceprint")
    ap.add_argument("--enroll", type=int, metavar="N", help="record the owner's voice N times and save the voiceprint")
    ap.add_argument("--enroll-files", nargs="+", metavar="FILE",
                    help="make the voiceprint from saved recordings (files or a folder) instead of recording")
    ap.add_argument("--no-speaker", action="store_true", help="accept any voice")
    ap.add_argument("--watch", action="store_true",
                    help="MS3 demo mode: run forever, listen only while the Pico is LOCKED, report every result")
    ap.add_argument("-v", "--verbose", action="store_true")             # debug output
    args = ap.parse_args()              # read the command line
    if args.watch:                      # watch = loop + report, never exits on CORRECT
        args.loop = args.report = True
    answer = args.answer.lower().strip()                # lower case, no spaces around it

    model = load_model(args.model)      # load once, use for every attempt
    print(f"Riddle answer: '{answer}'. Model loaded.")  # ready

    spk_model, voiceprint = None, None
    if not args.no_speaker:
        spk_model = load_spk_model(args.spk_model)
        if args.enroll_files:
            return enroll_from_files(args, model, spk_model, answer)
        if args.enroll:
            return enroll(args, model, spk_model, answer)
        voiceprint = load_voiceprint(args.voiceprint)
        if voiceprint is None:
            sys.exit(f"No voiceprint '{args.voiceprint}' yet. Record the owner first:\n"
                     "  python voice_unlock.py --enroll 5\n"
                     "(or run with --no-speaker to accept any voice)")
        print(f"Speaker check ON (threshold {voiceprint[1]:.2f}).")

    while True:                         # one pass = one attempt
        if args.watch:                  # only listen while the game is LOCKED
            try:
                state = http_get(f"{args.pico}/state").json().get("game", {}).get("state")
            except ConnectionError as e:
                print(f"Error: {e}")
                time.sleep(2)
                continue
            if state != "LOCKED":
                time.sleep(1)           # game in progress: check again in 1 s
                continue
        try:                            # recording may fail
            if args.wav:                # a saved file was given
                with open(args.wav, "rb") as f:         # open it
                    wav_bytes = f.read()                # use it as the recording
            elif args.source == "laptop":               # test mode
                wav_bytes = record_on_laptop()          # record from the laptop's mic
            else:                       # normal mode
                wav_bytes = record_on_pico(args.pico)   # record from the arm's mic

            result, text, conf = decide(model, wav_bytes, answer, args.verbose, spk_model, voiceprint)  # recognise and judge it
        except (ConnectionError, TimeoutError, RuntimeError, ValueError) as e:  # known problems
            print(f"Error: {e}")        # show what went wrong
            if not args.loop or args.wav:               # single attempt: give up
                return 2                # exit code for an error
            time.sleep(2)               # wait before trying again
            continue                    # next attempt

        print(f"[{result.upper()}] {MESSAGES[result]}")                 # show the result
        if args.report and not args.wav:                # only report live attempts
            report_to_pico(args.pico, result)           # send it to the Pico

        if args.watch:                  # keep going for the next player
            time.sleep(1.5 if result != CORRECT else 3)
            continue
        if result == CORRECT or not args.loop or args.wav:              # finished?
            return 0 if result == CORRECT else 1        # exit code
        time.sleep(1)                   # short pause before the next attempt


if __name__ == "__main__":              # only when run directly, not when imported
    sys.exit(main())                    # pass the exit code to the shell
