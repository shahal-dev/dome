# dome

Static website for **IUB CORE**, the 2.3 m rotating dome observatory for CASSA, Independent University, Bangladesh.

- `/` home page
- `/dome/` interactive 3D explorer: step through the build, X-ray and cutaway, control room
- `/parts/` parts viewer with cut-list CSV
- `/manual/`, `/feasibility/` build manual and feasibility review
- `/drawings/`, `/downloads/` construction drawings, 3D model (GLB), build film

Plain static files, no build step. On Vercel, import this repo with the framework preset "Other" and the root directory left as `/`; `vercel.json` sets clean URLs and caching.

Design by Md. Shahadat Hossain Shahal.
