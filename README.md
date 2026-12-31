# Route Optimizer (API)

Give it up to 25 stops and it returns the fastest order to visit them by car, with the drive time and distance of every leg and how much you save compared with your original order.

- **Live demo:** https://route-optimizer-web-vernando.vercel.app
- **Frontend:** [route-optimizer-web](https://github.com/vcagie/route-optimizer-web)

It is one Python serverless function on Vercel, using Google OR-Tools and real road travel times from [openrouteservice](https://openrouteservice.org).

## How it works

1. **Check the request.** Bad coordinates, duplicate ids and too many stops are rejected with a clear message.
2. **Get real drive times.** One openrouteservice call returns the time and distance between every pair of stops, so one-way streets and rivers count. Straight-line distance would miss them.
3. **Find the best order**, optimizing for drive time:

   | Stops | Solver | Result |
   | --- | --- | --- |
   | up to 15 | Held-Karp (exact dynamic programming) | Proven optimal |
   | 16 to 25 | OR-Tools with guided local search, 2-second limit | Very good, not proven |

4. **Compare.** The original order is measured with the same drive times, so the saving is a fair number.

### Why two solvers

The exact solver's work roughly doubles with every extra stop. At 15 stops it takes about half a second on a laptop, and the answer is guaranteed to be the best one. Above that, a time-limited search gives a good route without making anyone wait. The response says which solver ran, and `optimal` is only `true` when the result is proven.

## API

`POST /api/optimize`

```bash
curl -X POST https://route-optimizer-api-vernando.vercel.app/api/optimize \
  -H "Content-Type: application/json" \
  -d '{
    "mode": "round-trip",
    "locations": [
      { "id": "eiffel",   "lat": 48.8584, "lng": 2.2945 },
      { "id": "bastille", "lat": 48.8532, "lng": 2.3692 },
      { "id": "arc",      "lat": 48.8738, "lng": 2.2950 },
      { "id": "louvre",   "lat": 48.8606, "lng": 2.3376 }
    ]
  }'
```

| Field | Required | Meaning |
| --- | --- | --- |
| `locations` | yes | 2 to 25 stops, each with a unique `id`, `lat` and `lng` |
| `mode` | no | `round-trip` (default) or `one-way` |
| `start_id` | no | Where the route starts. Default: the first location |
| `end_id` | no | Where a one-way route must end. Ignored for round trips |

Response (shortened):

```json
{
  "mode": "round-trip",
  "order": ["eiffel", "bastille", "louvre", "arc"],
  "optimal": true,
  "solver": "held-karp",
  "total_distance_m": 16415.2,
  "total_duration_s": 2889.8,
  "legs": [
    { "from_id": "eiffel", "to_id": "bastille", "distance_m": 7813.4, "duration_s": 1216.0 }
  ],
  "baseline": {
    "order": ["eiffel", "bastille", "arc", "louvre"],
    "total_distance_m": 23616.5,
    "total_duration_s": 3847.9
  }
}
```

Errors come back as `{ "error": "..." }`: `400` for an invalid request, `502` when the routing service fails or no road connects the stops.

## Run it locally

You need Python 3 and a free [openrouteservice](https://openrouteservice.org) API key.

```bash
python -m venv venv
source venv/bin/activate        # Windows: venv\Scripts\activate
pip install -r requirements.txt

export ORS_API_KEY=your-key     # PowerShell: $env:ORS_API_KEY = "your-key"
python run_local.py
```

The API then listens on `http://localhost:8765/api/optimize`. To use it from the frontend, set `VITE_API_BASE_URL=http://localhost:8765/api` there.

To deploy, import the repo in Vercel and add `ORS_API_KEY` as an environment variable.

## Limits

- One vehicle, with no time windows or load capacity.
- Drive times don't include live traffic.
- At most 25 stops per request.
- No automated tests yet.
