------------------------------- MODULE KLoad -------------------------------
(***************************************************************************)
(* The K Load protocol: laptops upload, the robot checks, stores, starts   *)
(* and either confirms a bundle or runs no team code. Power can fail between any   *)
(* two storage steps. This is a model. It says nothing about typing        *)
(* mistakes in the Java, which is what core/src/test is for.               *)
(*                                                                         *)
(* Bundles are numbered by their build number, 1..N. Each has a kind:      *)
(*   good     loads and stays healthy                                      *)
(*   throws   loading fails with an exception                              *)
(*   kills    loading takes the whole app down                             *)
(*   damaged  bytes do not match the signature                             *)
(*   stale    built for other libraries than the installed app has         *)
(*                                                                         *)
(* Left out: laptops taking an upload back, lost replies, storage that     *)
(* fails instead of losing power, a damaged state file, a power cut inside *)
(* a trial start's own code. The Java tests cover those.                   *)
(*                                                                         *)
(* Bug = "none" is the real protocol. Every other value breaks one rule on *)
(* purpose, and check.sh requires TLC to catch each of them.               *)
(***************************************************************************)
EXTENDS Naturals, FiniteSets

CONSTANTS N, MaxCuts, MaxOpModes, MaxUploads, MaxInstalls, TrialStarts, Bug

B     == 1..N
Base  == 0            \* The code in the installed app. Also "no pending bundle".
NoCode == N + 1       \* No team code at all, after a failure.
Kinds == {"good", "throws", "kills", "damaged", "stale"}

State == [app: 0..MaxInstalls, highest: 0..N, cur: 0..NoCode, good: BOOLEAN, tries: 0..TrialStarts + 1,
          pend: 0..N]
Fresh == [app |-> 0, highest |-> 0, cur |-> Base, good |-> TRUE, tries |-> 0, pend |-> Base]
Torn  == [torn |-> TRUE]   \* A state file cut off half way.

VARIABLES
  kind,       \* B -> Kinds, fixed for a whole run
  upload,     \* B -> "none", "part", "full": the folder adb writes to
  inbox,      \* B -> "none", "part", "full": the folder the robot reads
  uploads,    \* uploads started so far
  file,       \* B -> "none", "part", "full": the robot's private bundle store, as seen now
  fsafe,      \* B -> TRUE if the file's bytes are synced
  nsafe,      \* B -> TRUE if the file's name is synced
  st,         \* the state file as seen now
  stOld,      \* what a power cut may bring back instead of st
  mem,        \* the state the running engine holds
  next,       \* the state being saved
  pc, job, after,  \* the engine's place, its bundle, and where it goes after a save
  running,    \* what code is loaded
  opmode,     \* TRUE while an OpMode runs
  opmodes, cuts,
  starts,     \* ghost: B -> times this bundle was started
  accepts,    \* ghost: B -> times this bundle was durably accepted
  proven,     \* ghost: bundles that were durably confirmed
  app,        \* which full install the robot has
  tag,        \* B -> the install the laptop named when it sent the bundle
  from,       \* ghost: B -> that name, for the bundles the robot took
  last,       \* ghost: the newest bundle that was durably made the one to start
  told        \* B -> what the laptop reported: "none", "ok", "refused"

vars == <<kind, upload, inbox, uploads, file, fsafe, nsafe, st, stOld, mem, next, pc, job, after,
          running, opmode, opmodes, cuts, starts, accepts, proven, app, tag, from, last, told>>

disk   == <<file, fsafe, nsafe>>
laptop == <<upload, inbox, uploads, tag, told>>
ghosts == <<starts, accepts, proven, from, last>>
world  == <<opmode, opmodes, cuts, kind, app>>

Verified(d) == kind[d] \notin {"damaged", "stale"}

Init ==
  /\ kind \in [B -> Kinds]
  /\ upload = [d \in B |-> "none"] /\ inbox = [d \in B |-> "none"] /\ uploads = 0
  /\ file = [d \in B |-> "none"] /\ fsafe = [d \in B |-> TRUE] /\ nsafe = [d \in B |-> TRUE]
  /\ st = Fresh /\ stOld = {} /\ mem = Fresh /\ next = Fresh
  /\ pc = "idle" /\ job = 0 /\ after = "idle"
  /\ running = Base /\ opmode = FALSE /\ opmodes = 0 /\ cuts = 0
  /\ starts = [d \in B |-> 0] /\ accepts = [d \in B |-> 0] /\ proven = {}
  /\ told = [d \in B |-> "none"]
  /\ app = 0 /\ tag = [d \in B |-> 0] /\ from = [d \in B |-> 0] /\ last = Base

--------------------------------------------------------------------------
(* Laptops. Any number of them, in any order, including sending the same   *)
(* bundle again later. adb may stop half way at any time.                  *)

Target == IF Bug = "watched-folder" THEN "inbox" ELSE "upload"

StartUpload(d) ==
  /\ uploads < MaxUploads
  /\ upload[d] = "none" /\ inbox[d] = "none"
  /\ uploads' = uploads + 1 /\ tag' = [tag EXCEPT ![d] = app]
  /\ IF Target = "inbox" THEN inbox' = [inbox EXCEPT ![d] = "part"] /\ UNCHANGED upload
                         ELSE upload' = [upload EXCEPT ![d] = "part"] /\ UNCHANGED inbox
  /\ UNCHANGED <<told, disk, st, stOld, mem, next, pc, job, after, running, ghosts, world>>

FinishUpload(d) ==
  /\ \/ /\ upload[d] = "part" /\ upload' = [upload EXCEPT ![d] = "full"] /\ UNCHANGED inbox
     \/ /\ Bug = "watched-folder" /\ inbox[d] = "part"
        /\ inbox' = [inbox EXCEPT ![d] = "full"] /\ UNCHANGED upload
  /\ UNCHANGED <<uploads, tag, told, disk, st, stOld, mem, next, pc, job, after, running, ghosts, world>>

HandOver(d) ==
  /\ upload[d] = "full" /\ inbox[d] = "none"
  /\ upload' = [upload EXCEPT ![d] = "none"] /\ inbox' = [inbox EXCEPT ![d] = "full"]
  \* Sloth 0.3.2 waits on a file named "lock" while the robot makes "sloth.lock", so it never waits.
  /\ told' = IF Bug = "lock-name" THEN [told EXCEPT ![d] = "ok"] ELSE told
  /\ UNCHANGED <<uploads, tag, disk, st, stOld, mem, next, pc, job, after, running, ghosts, world>>

\* The laptop reads the robot's own answer: only a confirmed bundle counts as done.
ReadAnswer(d) ==
  /\ told[d] = "none" /\ pc = "idle"
  /\ mem.cur = d /\ mem.good /\ running = d
  /\ told' = [told EXCEPT ![d] = "ok"]
  /\ UNCHANGED <<upload, inbox, uploads, tag, disk, st, stOld, mem, next, pc, job, after, running, ghosts, world>>

--------------------------------------------------------------------------
(* Saving the state: write state.new, sync it, rename, sync the folder.    *)

Save(s, then) == next' = s /\ after' = then /\ pc' = "save1"

SaveWrite ==
  /\ pc = "save1"
  /\ IF Bug = "state-in-place"
     THEN /\ stOld' = {Torn, next} /\ st' = Torn /\ pc' = "save3"
     ELSE /\ pc' = "save2" /\ UNCHANGED <<st, stOld>>
  /\ UNCHANGED <<laptop, disk, mem, next, job, after, running, ghosts, world>>

\* The rename. Until the folder is synced, a cut may bring back the old state.
SaveRename ==
  /\ pc = "save2"
  /\ stOld' = stOld \cup {st} /\ st' = next /\ pc' = "save3"
  /\ UNCHANGED <<laptop, disk, mem, next, job, after, running, ghosts, world>>

SaveSync ==
  /\ pc = "save3"
  /\ st' = next /\ stOld' = {} /\ mem' = next /\ pc' = after
  /\ accepts' = IF next.pend # Base /\ next.pend # mem.pend
                THEN [accepts EXCEPT ![next.pend] = @ + 1] ELSE accepts
  /\ proven' = IF next.good /\ next.cur \in B THEN proven \cup {next.cur} ELSE proven
  /\ last' = IF next.cur \in B THEN next.cur ELSE last
  /\ UNCHANGED <<laptop, disk, next, job, after, running, starts, from, world>>

--------------------------------------------------------------------------
(* Taking a bundle in, also while an OpMode runs. It is stopped only after the bundle was checked and stored. *)

Take(d) ==
  /\ pc = "idle" /\ inbox[d] # "none"
  /\ inbox' = [inbox EXCEPT ![d] = "none"]
  /\ LET known == d \in {mem.pend, mem.cur}
         ok == /\ inbox[d] = "full" \/ Bug = "watched-folder"
               /\ Verified(d) \/ Bug = "no-check"
               /\ d > mem.highest \/ Bug = "replay"
               /\ tag[d] = app \/ Bug = "old-inbox"
     IN IF ~known /\ ok
        THEN /\ job' = d /\ pc' = "put1" /\ from' = [from EXCEPT ![d] = tag[d]]
             /\ file' = IF inbox[d] = "part" THEN [file EXCEPT ![d] = "part"] ELSE file
             /\ UNCHANGED told
        ELSE /\ UNCHANGED <<job, pc, file, from>>
             /\ told' = IF ~known THEN [told EXCEPT ![d] = "refused"] ELSE told
  /\ UNCHANGED <<upload, uploads, tag, fsafe, nsafe, st, stOld, mem, next, after, running,
                 starts, accepts, proven, last, world>>

\* Staging is emptied at every start, so its write and sync only matter through the flag fsafe.
PutRename ==
  /\ pc = "put1"
  /\ file' = [file EXCEPT ![job] = IF @ = "part" THEN "part" ELSE "full"]
  /\ fsafe' = [fsafe EXCEPT ![job] = Bug # "no-file-sync"]
  /\ nsafe' = [nsafe EXCEPT ![job] = FALSE]
  /\ pc' = "put2"
  /\ UNCHANGED <<laptop, st, stOld, mem, next, job, after, running, ghosts, world>>

Pending == [mem EXCEPT !.pend = job, !.highest = IF job > @ THEN job ELSE @]

PutSync ==
  /\ pc = "put2"
  /\ nsafe' = IF Bug = "no-folder-sync" THEN nsafe ELSE [nsafe EXCEPT ![job] = TRUE]
  /\ IF Bug = "delete-early" THEN pc' = "gcfirst" /\ UNCHANGED <<next, after>>
                             ELSE Save(Pending, "gc")
  /\ UNCHANGED <<laptop, file, fsafe, st, stOld, mem, job, running, ghosts, world>>

Collect(s) == file' = [d \in B |-> IF d \in {s.cur, s.pend} THEN file[d] ELSE "none"]

GcFirst ==
  /\ pc = "gcfirst" /\ Collect([Pending EXCEPT !.cur = Base]) /\ Save(Pending, "gc")
  /\ UNCHANGED <<laptop, fsafe, nsafe, st, stOld, mem, job, running, ghosts, world>>

\* A delete that is lost in a cut only leaves a file nobody points to, so deletes count at once.
Gc ==
  /\ pc = "gc" /\ Collect(mem) /\ pc' = "idle"
  /\ UNCHANGED <<laptop, fsafe, nsafe, st, stOld, mem, next, job, after, running, ghosts, world>>

--------------------------------------------------------------------------
(* Starting code. *)

Promote(s) == [s EXCEPT !.cur = s.pend, !.pend = Base, !.good = FALSE, !.tries = 1]
Stop(s) == [s EXCEPT !.cur = IF Bug = "runs-installed-app-instead" THEN Base ELSE NoCode, !.good = TRUE, !.tries = 0]

\* The OpMode did not stop in time, or one was started just before the restart. The bundle is dropped, so it can't start later on.
Drop ==
  /\ pc = "idle" /\ mem.pend # Base /\ opmode
  /\ Save([mem EXCEPT !.pend = Base], "idle")
  /\ UNCHANGED <<laptop, disk, st, stOld, mem, job, running, ghosts, world>>

\* The robot restarts the app, and Boot starts the pending bundle. Not a power cut: the kernel still has
\* every write. Restarting ends an OpMode if one runs, which is why it must wait.
Activate ==
  /\ pc = "idle" /\ mem.pend # Base
  /\ ~opmode \/ Bug = "no-idle-check"
  /\ pc' = "boot" /\ running' = Base /\ opmode' = FALSE
  /\ UNCHANGED <<laptop, disk, st, stOld, mem, next, job, after, ghosts, opmodes, cuts, kind, app>>

Loadable(d) == file[d] = "full" /\ Verified(d)

Launch ==
  /\ pc = "launch"
  /\ LET d == mem.cur IN
     \/ /\ d \in {Base, NoCode} /\ running' = d /\ pc' = "gc"
        /\ UNCHANGED <<starts, next, after, cuts, opmode>>
     \/ /\ d \in B /\ ~Loadable(d) /\ Bug \notin {"watched-folder", "no-check"}
        /\ Save(Stop(mem), "launch") /\ UNCHANGED <<running, starts, cuts, opmode>>
     \/ /\ d \in B
        /\ (Loadable(d) \/ Bug \in {"watched-folder", "no-check"})
        /\ starts' = [starts EXCEPT ![d] = IF @ > TrialStarts THEN @ ELSE @ + 1]
        /\ CASE kind[d] = "throws" -> Save(Stop(mem), "launch") /\ UNCHANGED <<running, cuts, opmode>>
             [] kind[d] = "kills"  -> pc' = "dead" /\ UNCHANGED <<next, after, running, cuts, opmode>>
             [] OTHER -> running' = d /\ pc' = "gc" /\ UNCHANGED <<next, after, cuts, opmode>>
  /\ UNCHANGED <<laptop, disk, st, stOld, mem, job, accepts, proven, from, last, opmodes, kind, app>>

\* The health window passed.
Confirm ==
  /\ pc = "idle" /\ running \in B /\ running = mem.cur
  /\ ~mem.good
  /\ Save([mem EXCEPT !.good = TRUE, !.tries = 0], "idle")
  /\ UNCHANGED <<laptop, disk, st, stOld, mem, job, running, ghosts, world>>

\* The app crashed during the trial. K Load writes that down and ends what is left of it.
Crash ==
  /\ pc = "idle" /\ running \in B /\ running = mem.cur /\ ~mem.good
  /\ Save(Stop(mem), "boot") /\ running' = Base /\ opmode' = FALSE
  /\ UNCHANGED <<laptop, disk, st, stOld, mem, job, ghosts, opmodes, cuts, kind, app>>

--------------------------------------------------------------------------
(* Power cuts, app deaths and starting again. *)

Off ==  \* What is left when everything stops now.
  /\ \E keep \in SUBSET {d \in B : ~nsafe[d]}, whole \in SUBSET {d \in B : ~fsafe[d]} :
       file' = [d \in B |-> IF ~nsafe[d] /\ d \notin keep THEN "none"
                            ELSE IF ~fsafe[d] /\ d \notin whole /\ file[d] # "none" THEN "part"
                            ELSE file[d]]
  /\ fsafe' = [d \in B |-> TRUE] /\ nsafe' = [d \in B |-> TRUE]
  /\ st' \in {st} \cup stOld /\ stOld' = {}
  /\ running' = Base /\ opmode' = FALSE /\ pc' = "boot"

PowerCut ==
  /\ cuts < MaxCuts /\ cuts' = cuts + 1 /\ Off
  /\ UNCHANGED <<laptop, mem, next, job, after, ghosts, opmodes, kind, app>>

\* A full install stops the app at any moment. Uploads and the private store stay where they are.
\* It may lose unsynced writes too, as if the power went. That is harsher than real life.
Install ==
  /\ app < MaxInstalls /\ app' = app + 1 /\ Off /\ last' = Base
  /\ UNCHANGED <<laptop, mem, next, job, after, starts, accepts, proven, from, opmodes, cuts, kind>>

\* Not a power cut, so it costs no budget: the kernel still has every write.
AppDied ==
  /\ pc = "dead" /\ pc' = "boot" /\ running' = Base /\ opmode' = FALSE
  /\ UNCHANGED <<laptop, disk, st, stOld, mem, next, job, after, ghosts, opmodes, cuts, kind, app>>

Boot ==
  /\ pc = "boot" /\ st # Torn
  /\ mem' = st /\ proven' = IF st.good /\ st.cur \in B THEN proven \cup {st.cur} ELSE proven
  /\ last' = IF st.app = app /\ st.cur \in B THEN st.cur ELSE last
  /\ IF st.app # app THEN Save([Fresh EXCEPT !.app = app, !.highest = st.highest], "launch")
     ELSE IF st.pend # Base THEN Save(Promote(st), "launch")
     ELSE IF st.cur \in B /\ ~st.good /\ st.tries >= TrialStarts /\ Bug # "no-counting"
          THEN Save(Stop(st), "launch")
     ELSE IF st.cur \in B /\ ~st.good /\ Bug # "no-counting"
          THEN Save([st EXCEPT !.tries = @ + 1], "launch")
     ELSE pc' = "launch" /\ UNCHANGED <<next, after>>
  /\ UNCHANGED <<laptop, disk, st, stOld, job, running, starts, accepts, from, world>>

--------------------------------------------------------------------------
(* Drivers, and K Load, which presses STOP for a bundle that waits. If the SDK has to end the app for an OpMode that ignores it, that is a PowerCut here. *)

StartOpMode ==
  /\ pc = "idle" /\ ~opmode /\ opmodes < MaxOpModes
  /\ opmode' = TRUE /\ opmodes' = opmodes + 1
  /\ UNCHANGED <<laptop, disk, st, stOld, mem, next, pc, job, after, running, ghosts, cuts, kind, app>>

StopOpMode ==
  /\ opmode /\ opmode' = FALSE
  /\ UNCHANGED <<laptop, disk, st, stOld, mem, next, pc, job, after, running, ghosts, opmodes, cuts, kind, app>>

--------------------------------------------------------------------------
Robot == \/ SaveWrite \/ SaveRename \/ SaveSync \/ PutRename \/ PutSync \/ GcFirst \/ Gc
         \/ Launch \/ Boot \/ AppDied

Next == \/ Robot \/ Drop \/ Activate \/ Confirm \/ Crash \/ PowerCut \/ Install \/ StartOpMode \/ StopOpMode
        \/ \E d \in B : StartUpload(d) \/ FinishUpload(d) \/ HandOver(d) \/ ReadAnswer(d) \/ Take(d)

Spec == Init /\ [][Next]_vars

\* The robot keeps going, drivers stop their OpModes, and a laptop that finished an upload hands it over.
FairSpec == Spec /\ WF_vars(Robot) /\ WF_vars(Drop) /\ WF_vars(Activate) /\ WF_vars(Confirm) /\ WF_vars(StopOpMode)
                 /\ \A d \in B : WF_vars(HandOver(d)) /\ WF_vars(Take(d))

--------------------------------------------------------------------------
(* What must always hold. *)

OnlyCheckedCodeRuns == running \in B => Verified(running) /\ file[running] = "full"

\* Whatever a cut leaves behind, the state file is whole and names only bundles that are really there.
Points(s) == s # Torn /\ \A d \in {s.cur, s.pend} \ {Base, NoCode} :
                           file[d] = "full" /\ fsafe[d] /\ nsafe[d]
DiskAlwaysMakesSense == \A s \in {st} \cup stOld : Points(s)

BrokenCodeStopsTrying == \A d \in B : kind[d] = "kills" => starts[d] <= TrialStarts
NothingIsAcceptedTwice == \A d \in B : accepts[d] <= 1
\* Once a push was made the one to start, nothing older ever runs in its place: not an older push, not the installed app.
\* Only newer code, no team code at all, or a full install.
NothingOlderStandsIn == pc = "idle" => running >= last
\* Confirmed code is stopped only by newer code that did not work, or by a full install.
ConfirmedCodeSurvives == pc = "idle" /\ running = NoCode => last \notin proven
\* A bundle sent before a full install never replaces the code in that install.
NewInstallWins == running \in B => from[running] = app
DoneMeansItRan == \A d \in B : told[d] = "ok" => d \in proven

\* Code never changes under a running OpMode. Losing power ends the OpMode too.
CodeHoldsStillInOpModes == [][opmode /\ opmode' => running' = running]_vars
\* Only STOP, lost power, a full install or its own crash ends an OpMode. K Load's restart never does.
OpModesAreNeverCutShort == [][opmode /\ ~opmode' => pc' = pc \/ cuts' # cuts \/ app' # app \/ next'.cur = NoCode]_vars
CounterOnlyGoesUp == [][mem'.highest >= mem.highest]_vars

\* In the end the robot settles on code that was confirmed, on the installed app, or on none, with nothing left over.
ItSettles == <>[](pc = "idle" /\ mem.pend = Base /\ running = mem.cur /\ (running \in {Base, NoCode} \/ mem.good))
=============================================================================
