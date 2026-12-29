# Computer program

Receives scans from the headset over Wi-Fi, builds each model with the
photos-to-model script in `reconstruct`, and sends the result back to the headset.

**Not yet tried with a real headset or on Windows.** See [Tests](#tests).

## Set up

1. Install the `rmscan` environment as described in `reconstruct/README.md`.
   This program needs nothing else. It expects `reconstruct` next to this folder;
   otherwise pass `--scan-script PATH_TO_scan.py`.
2. Connect the computer and the headset to the same Wi-Fi or router.

## Use

1. Start the program and leave the window open:

   ```
   conda activate rmscan
   python receive.py
   ```

   The first time, Windows asks whether Python may use the network. Allow it for
   **private** networks. Your Wi-Fi must also be set to "Private network" in the
   Windows network settings.
2. In the headset, take the photos and press **A** or **X**. The panel shows the progress.
3. The first time, the headset shows a code of four digits. If the computer asks about
   the same code, type `y`. The computer remembers this headset.
4. When the controllers buzz and the panel says `MODEL READY`, press a thumbstick
   to see the model.

Building takes minutes, not seconds. Meanwhile you can scan the next object, take off the
headset or close the app. Whatever is unfinished continues when both programs run again.

Scans and models are kept in the `RMScan` folder in your user folder. `models/SCAN/model.glb`
is the full model, for Blender for example. Use `--folder` for another place.

| Option | Use |
|---|---|
| `--rebuild SCAN` | Build a scan again, for example after a failure. The headset fetches the result if it did not have one yet |
| `--scan-arguments="--detail fast"` | Pass options to the photos-to-model script |
| `--usb` | Connect through a USB cable instead of Wi-Fi. Needs `adb`, and has to be started again after unplugging |

## If the headset says COMPUTER NOT FOUND

- Check that `receive.py` is running and that both devices use the same network. Guest
  networks often keep devices apart.
- Check the Windows network settings from step 1. A VPN can also get in the way.
- Use a USB cable: start `python receive.py --usb`.

## Privacy

Photos go straight from the headset to the computer, never to the internet. They are not
encrypted, so use this on a network you trust. Only headsets you accepted can send scans or
read models. To forget them all, delete `headsets.json` in the `RMScan` folder.

## How it works

The headset looks for the computer by UDP broadcast on port 47810 and then uses HTTP on port
47811. With `--usb`, `adb reverse` makes that port reachable through the cable.

| Request | Meaning |
|---|---|
| `GET /v1/hello` | 200 if this headset is accepted, 401 if not (yet) |
| `GET /v1/scans/SCAN` | First line `missing`, `building`, `received`, `done` or `failed`; second line a text for the panel |
| `GET /v1/scans/SCAN/files` | Files that are here already, one `SIZE NAME` per line |
| `PUT /v1/scans/SCAN/files/NAME` | Sends one file |
| `POST /v1/scans/SCAN/complete/COUNT` | All files were sent; starts the build |
| `GET /v1/scans/SCAN/model` | The model for the headset |

Every request carries the headset's random key (`X-RMScan-Key`) and the code on its panel
(`X-RMScan-Code`). `headset_model.py` describes the model file.

## Tests

`tests/test_transfer.py` runs this program against the headset's own transfer code, on Linux
and with a stand-in for the slow photos-to-model script. It covers accepting and refusing a
headset, uploads that were cut off, restarts on both sides and rebuilding a failed scan. From
the repository's main folder:

```
g++ -std=c++20 quest-capture/tests/transfer_test.cpp quest-capture/app/src/main/cpp/{transfer,net,model,core}.cpp -pthread -o transfer_test
python computer/tests/test_transfer.py ./transfer_test SOME_MODEL.glb
```

One full run was made with the real script on Linux: 46 photos from the public
[templeRing](https://vision.middlebury.edu/mview/data/) set went from the headset's transfer
code to this program, found by broadcast, and the finished model came back.
