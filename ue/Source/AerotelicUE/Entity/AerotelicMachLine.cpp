#include "AerotelicMachLine.h"

#include "HAL/FileManager.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformMisc.h"
#include "Misc/FileHelper.h"
#include "Misc/Guid.h"
#include "Misc/Paths.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#ifdef GetEnvironmentVariable
#undef GetEnvironmentVariable
#endif

DEFINE_LOG_CATEGORY_STATIC(LogAerotelicMachLine, Log, All);

namespace AerotelicMachLine
{
	namespace
	{
		using aerotelic::Vec3;
		using aerotelic::TriMesh;
		namespace tripanel = aerotelic::tripanel;

		FString ToolsDir() { return FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectDir(), TEXT("tools"))); }

		// A folder MachLine can take as a path: no '.' anywhere before the file's extension.
		FString DotFreeTempDir()
		{
			FString Base = FPaths::ConvertRelativePathToFull(FPlatformProcess::UserTempDir());
			if (Base.Contains(TEXT(".")))
			{
				Base = TEXT("C:/aerotelic_tmp");
			}
			return FPaths::Combine(Base, TEXT("aerotelic_machline_") + FGuid::NewGuid().ToString(EGuidFormats::Short).Replace(TEXT("."), TEXT("_")).Replace(TEXT("-"), TEXT("_")));
		}

		FString F(double V) { return FString::Printf(TEXT("%.12g"), V); }

		// Legacy VTK 3.0 polydata, one shared point list, triangles only, no
		// data: what MachLine's reader wants. The meshes go in order, their
		// vertices one list; OutCellBody says which mesh each cell is.
		bool WritePolydata(const std::vector<const TriMesh*>& Meshes, const FString& Path, std::vector<int>& OutCellBody)
		{
			FString T;
			size_t NV = 0, NT = 0;
			for (const TriMesh* M : Meshes) { NV += M->vertices.size(); NT += M->triangles.size(); }
			T.Reserve(static_cast<int32>(NV * 60 + NT * 24 + 200));
			T += TEXT("# vtk DataFile Version 3.0\nAerotelic bodies for MachLine\nASCII\nDATASET POLYDATA\n");
			T += FString::Printf(TEXT("POINTS %d float\n"), static_cast<int32>(NV));
			for (const TriMesh* M : Meshes)
				for (const Vec3& P : M->vertices) T += FString::Printf(TEXT("%.10g %.10g %.10g\n"), P.x, P.y, P.z);
			T += FString::Printf(TEXT("POLYGONS %d %d\n"), static_cast<int32>(NT), static_cast<int32>(4 * NT));
			OutCellBody.clear();
			OutCellBody.reserve(NT);
			int Base = 0;
			for (size_t b = 0; b < Meshes.size(); ++b)
			{
				for (const auto& Tri : Meshes[b]->triangles)
				{
					T += FString::Printf(TEXT("3 %d %d %d\n"), Tri[0] + Base, Tri[1] + Base, Tri[2] + Base);
					OutCellBody.push_back(static_cast<int>(b));
				}
				Base += static_cast<int>(Meshes[b]->vertices.size());
			}
			return FFileHelper::SaveStringToFile(T, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
		}

		// MachLine's body VTK back: its points (the input's first, then the
		// clones it made at the shedding edges), its triangles (the input's
		// in order, their vertices re-pointed at clones where it split them),
		// one CELL_DATA scalar and one POINT_DATA scalar.
		struct FResultVtk
		{
			std::vector<Vec3> Points;
			std::vector<std::array<int, 3>> Triangles;
			TArray<double> Cell, Point;
		};
		bool ReadResultVtk(const FString& Path, const FString& CellScalar, const FString& PointScalar, FResultVtk& Out, FString& OutError)
		{
			TArray<FString> Lines;
			if (!FFileHelper::LoadFileToStringArray(Lines, *Path)) { OutError = TEXT("could not read ") + Path; return false; }
			int32 NCells = 0, NPoints = 0;
			bool bInCell = false, bInPoint = false;
			for (int32 i = 0; i < Lines.Num(); ++i)
			{
				const FString& L = Lines[i];
				if (L.StartsWith(TEXT("POINTS")))
				{
					TArray<FString> Parts;
					L.ParseIntoArrayWS(Parts);
					const int32 N = Parts.Num() > 1 ? FCString::Atoi(*Parts[1]) : 0;
					Out.Points.clear();
					Out.Points.reserve(N);
					TArray<double> Vals;
					int32 j = i + 1;
					while (Vals.Num() < 3 * N && j < Lines.Num())
					{
						TArray<FString> V;
						Lines[j].ParseIntoArrayWS(V);
						for (const FString& S : V) Vals.Add(FCString::Atod(*S));
						++j;
					}
					if (Vals.Num() < 3 * N) { OutError = FString::Printf(TEXT("POINTS: %d of %d values"), Vals.Num(), 3 * N); return false; }
					for (int32 k = 0; k < N; ++k) Out.Points.push_back(Vec3{ Vals[3 * k], Vals[3 * k + 1], Vals[3 * k + 2] });
					i = j - 1;
					continue;
				}
				if (L.StartsWith(TEXT("POLYGONS")))
				{
					TArray<FString> Parts;
					L.ParseIntoArrayWS(Parts);
					const int32 N = Parts.Num() > 1 ? FCString::Atoi(*Parts[1]) : 0;
					Out.Triangles.clear();
					Out.Triangles.reserve(N);
					int32 j = i + 1;
					for (; Out.Triangles.size() < static_cast<size_t>(N) && j < Lines.Num(); ++j)
					{
						TArray<FString> V;
						Lines[j].ParseIntoArrayWS(V);
						if (V.Num() < 4 || FCString::Atoi(*V[0]) != 3) { OutError = TEXT("POLYGONS: a cell that is not a triangle"); return false; }
						Out.Triangles.push_back({ FCString::Atoi(*V[1]), FCString::Atoi(*V[2]), FCString::Atoi(*V[3]) });
					}
					i = j - 1;
					continue;
				}
				if (L.StartsWith(TEXT("CELL_DATA"))) { bInCell = true; bInPoint = false; NCells = FCString::Atoi(*L.Mid(9).TrimStartAndEnd()); continue; }
				if (L.StartsWith(TEXT("POINT_DATA"))) { bInPoint = true; bInCell = false; NPoints = FCString::Atoi(*L.Mid(10).TrimStartAndEnd()); continue; }
				if (!L.StartsWith(TEXT("SCALARS "))) continue;
				TArray<FString> Parts;
				L.ParseIntoArrayWS(Parts);
				if (Parts.Num() < 2) continue;
				const bool bWantCell = bInCell && Parts[1] == CellScalar;
				const bool bWantPoint = bInPoint && Parts[1] == PointScalar;
				if (!bWantCell && !bWantPoint) continue;
				const int32 N = bWantCell ? NCells : NPoints;
				TArray<double>& Vals = bWantCell ? Out.Cell : Out.Point;
				Vals.Reset(N);
				int32 j = i + 1;
				if (j < Lines.Num() && Lines[j].StartsWith(TEXT("LOOKUP_TABLE"))) ++j;
				while (Vals.Num() < N && j < Lines.Num())
				{
					TArray<FString> V;
					Lines[j].ParseIntoArrayWS(V);
					for (const FString& S : V) { if (Vals.Num() < N) Vals.Add(FCString::Atod(*S)); }
					++j;
				}
				if (Vals.Num() != N) { OutError = FString::Printf(TEXT("%s: %d of %d values"), *Parts[1], Vals.Num(), N); return false; }
			}
			return true;
		}

		double NumberIn(const TSharedPtr<FJsonObject>& O, const TCHAR* Field, double Default)
		{
			double V = Default;
			if (O.IsValid() && O->HasTypedField<EJson::Number>(Field)) O->TryGetNumberField(Field, V);
			return V;
		}

		// A polyline with exactly K points: a longer one resampled uniformly
		// by arc length, a shorter one given midpoints in its longest
		// segments (its kinks stay where they are).
		std::vector<Vec3> WithPoints(const std::vector<Vec3>& Path, int K)
		{
			std::vector<Vec3> P = Path;
			if (P.size() < 2) return P;
			if (static_cast<int>(P.size()) > K)
			{
				std::vector<double> S(P.size(), 0.0);
				for (size_t i = 1; i < P.size(); ++i) S[i] = S[i - 1] + aerotelic::Length(P[i] - P[i - 1]);
				std::vector<Vec3> R;
				R.reserve(K);
				size_t seg = 0;
				for (int k = 0; k < K; ++k)
				{
					const double s = S.back() * (static_cast<double>(k) / (K - 1));
					while (seg + 2 < P.size() && S[seg + 1] < s) ++seg;
					const double den = S[seg + 1] - S[seg];
					const double t = den > 0.0 ? std::clamp((s - S[seg]) / den, 0.0, 1.0) : 0.0;
					R.push_back(P[seg] + (P[seg + 1] - P[seg]) * t);
				}
				R.front() = P.front();
				R.back() = P.back();
				return R;
			}
			while (static_cast<int>(P.size()) < K)
			{
				size_t longest = 0;
				double best = -1.0;
				for (size_t i = 0; i + 1 < P.size(); ++i)
				{
					const double l = aerotelic::Length(P[i + 1] - P[i]);
					if (l > best) { best = l; longest = i; }
				}
				P.insert(P.begin() + longest + 1, (P[longest] + P[longest + 1]) * 0.5);
			}
			return P;
		}
	}

	FString FindExecutable()
	{
		FString P = FPlatformMisc::GetEnvironmentVariable(TEXT("AEROTELIC_MACHLINE"));
		if (!P.IsEmpty() && FPaths::FileExists(P)) return FPaths::ConvertRelativePathToFull(P);
		P = FPaths::Combine(ToolsDir(), TEXT("machline"), TEXT("machline.exe"));
		if (FPaths::FileExists(P)) return P;
		return FString();
	}

	bool IsAvailable(FString& OutWhy)
	{
		if (!FindExecutable().IsEmpty()) return true;
		OutWhy = TEXT("MachLine was not found: build it from the spike (devel_1\\machline_spike\\MachLine, gfortran) into ue\\tools\\machline\\machline.exe with the gfortran runtime DLLs beside it, or set AEROTELIC_MACHLINE to the executable.");
		return false;
	}

	FOptions& SessionOptions()
	{
		static FOptions Options = []()
		{
			FOptions O;
			const FString Wakes = FPlatformMisc::GetEnvironmentVariable(TEXT("AEROTELIC_MACHLINE_WAKES"));
			if (Wakes.Equals(TEXT("sharp"), ESearchCase::IgnoreCase)) O.bTaggedTrailingEdges = false;
			const FString Angle = FPlatformMisc::GetEnvironmentVariable(TEXT("AEROTELIC_MACHLINE_WAKE_ANGLE"));
			if (!Angle.IsEmpty() && FCString::Atod(*Angle) > 0.0) O.WakeSheddingAngleDeg = FCString::Atod(*Angle);
			return O;
		}();
		return Options;
	}

	tripanel::Solution Solve(const std::vector<tripanel::Body>& Bodies, const Vec3& FreeStream, const tripanel::Options& Options, const FOptions& ML)
	{
		const FString Exe = FindExecutable();
		if (Exe.IsEmpty()) { FString Why; IsAvailable(Why); throw std::runtime_error(TCHAR_TO_UTF8(*Why)); }
		if (Bodies.empty()) throw std::invalid_argument("MachLine: no bodies");
		const double VInf = aerotelic::Length(FreeStream);
		if (!(VInf > 0.0)) throw std::invalid_argument("MachLine: the free stream has no magnitude");
		const Vec3 D = FreeStream * (1.0 / VInf);

		// The job folder, dot-free, and the process's CWD.
		const bool bOwnDir = ML.JobDir.IsEmpty();
		const FString Dir = bOwnDir ? DotFreeTempDir() : FPaths::ConvertRelativePathToFull(ML.JobDir);
		IFileManager::Get().MakeDirectory(*Dir, true);
		struct FCleanup { FString Dir; bool bDelete; ~FCleanup() { if (bDelete) IFileManager::Get().DeleteDirectory(*Dir, false, true); } } Cleanup{ Dir, bOwnDir && !ML.bKeepJob && !FPlatformMisc::GetEnvironmentVariable(TEXT("AEROTELIC_MACHLINE_KEEP")).Len() };

		// A body wholly on the far side of the symmetry plane is the image of
		// one on this side (a mirrored entity's copy): left out, as before.
		const double Diag = [&]() { aerotelic::Box3 B; for (const auto& G : Bodies) B.Add(G.mesh.Bounds()); return B.Diagonal(); }();
		const double Tiny = std::max(1e-12, 1e-9 * Diag);
		std::vector<tripanel::Body> Kept;
		std::vector<int> KeptIndex;   // Kept -> Bodies
		for (size_t b = 0; b < Bodies.size(); ++b)
		{
			if (Options.symmetry_y.has_value())
			{
				const double Y0 = *Options.symmetry_y;
				const double Snap = std::max(Tiny, 1e-5 * Diag);
				double YMax = -1e300;
				for (const Vec3& Vt : Bodies[b].mesh.vertices) YMax = std::max(YMax, std::fabs(Vt.y - Y0) <= Snap ? Y0 : Vt.y);
				if (YMax <= Y0 + Tiny) continue;
			}
			Kept.push_back(Bodies[b]);
			KeptIndex.push_back(static_cast<int>(b));
		}
		if (Kept.empty()) throw std::runtime_error("MachLine: no body on the kept side of the symmetry plane");

		// The in-house preparation and wake plan: the bodies snapped and cut at
		// the plane, the strips from the tagged trailing edges with their
		// routed paths. Throws as the in-house solver would on a bad mesh.
		tripanel::WakePlan Plan = tripanel::PlanWakes(Kept, FreeStream, Options);
		if (Plan.bodies.size() != Kept.size()) throw std::runtime_error("MachLine: the wake plan did not cover every body");
		for (const auto& PB : Plan.bodies) if (PB.mesh.triangles.empty()) throw std::runtime_error("MachLine: the body '" + PB.name + "' has nothing on the kept side of the symmetry plane");

		// MachLine names the "top" panel of a shedding edge by file order (the
		// lower index), and its wake strips carry that convention; a chain
		// whose edges disagree loses its circulation. The two triangles of
		// every planned shedding edge are therefore written lower side
		// first: the one whose normal points less along the lift direction
		// (for a fin, less along +y). The strips' panel indices follow.
		Vec3 Up = Vec3{ 0.0, 0.0, 1.0 } - D * D.z;
		Up = aerotelic::LengthSq(Up) > 1e-24 ? aerotelic::Normalized(Up) : Vec3{ 0.0, 0.0, 1.0 };
		int Swapped = 0, Conflicts = 0;
		{
			std::vector<std::vector<int>> Pos(Plan.bodies.size());      // per body: original triangle -> position written
			std::vector<std::vector<char>> Moved(Plan.bodies.size());
			for (size_t k = 0; k < Plan.bodies.size(); ++k)
			{
				Pos[k].resize(Plan.bodies[k].mesh.triangles.size());
				for (size_t t = 0; t < Pos[k].size(); ++t) Pos[k][t] = static_cast<int>(t);
				Moved[k].assign(Pos[k].size(), 0);
			}
			auto NormalOf = [](const TriMesh& M, int T)
			{
				const auto& Tr = M.triangles[T];
				return aerotelic::Normalized(aerotelic::Cross(M.vertices[Tr[1]] - M.vertices[Tr[0]], M.vertices[Tr[2]] - M.vertices[Tr[0]]));
			};
			for (const tripanel::WakeStrip& S : Plan.strips)
			{
				if (S.body < 0 || S.body >= static_cast<int>(Plan.bodies.size())) continue;
				tripanel::WakePlan::PreparedBody& PB = Plan.bodies[S.body];
				TriMesh& M = PB.mesh;
				const int TU = S.upper - PB.first_panel, TL = S.lower - PB.first_panel;
				if (TU < 0 || TL < 0 || TU >= static_cast<int>(M.triangles.size()) || TL >= static_cast<int>(M.triangles.size())) continue;
				const Vec3 NU = NormalOf(M, TU), NL = NormalOf(M, TL);
				double KU = aerotelic::Dot(NU, Up), KL = aerotelic::Dot(NL, Up);
				if (std::fabs(KU - KL) < 0.05) { KU = NU.y; KL = NL.y; }
				const int Low = KU < KL ? TU : TL, High = KU < KL ? TL : TU;   // Low: the side facing away from the lift
				int& PLow = Pos[S.body][Low];
				int& PHigh = Pos[S.body][High];
				if (PLow < PHigh) continue;
				if (Moved[S.body][Low] || Moved[S.body][High]) { ++Conflicts; continue; }
				std::swap(M.triangles[PLow], M.triangles[PHigh]);
				std::swap(PB.parent[PLow], PB.parent[PHigh]);
				std::swap(PLow, PHigh);
				Moved[S.body][Low] = Moved[S.body][High] = 1;
				++Swapped;
			}
			for (tripanel::WakeStrip& S : Plan.strips)
			{
				if (S.body < 0 || S.body >= static_cast<int>(Plan.bodies.size())) continue;
				const tripanel::WakePlan::PreparedBody& PB = Plan.bodies[S.body];
				S.upper = PB.first_panel + Pos[S.body][S.upper - PB.first_panel];
				S.lower = PB.first_panel + Pos[S.body][S.lower - PB.first_panel];
			}
		}

		// PlanWakes keeps every input vertex (the dropped half's included), which
		// the in-house solver does not mind; MachLine places a control point at
		// every vertex and dies on one with no panel. The unused go, the strips'
		// edge vertices follow.
		for (size_t k = 0; k < Plan.bodies.size(); ++k)
		{
			tripanel::WakePlan::PreparedBody& PB = Plan.bodies[k];
			std::vector<int> Remap(PB.mesh.vertices.size(), -1);
			std::vector<Vec3> Verts;
			Verts.reserve(PB.mesh.vertices.size());
			for (auto& Tr : PB.mesh.triangles)
			{
				for (int c = 0; c < 3; ++c)
				{
					if (Remap[Tr[c]] < 0) { Remap[Tr[c]] = static_cast<int>(Verts.size()); Verts.push_back(PB.mesh.vertices[Tr[c]]); }
					Tr[c] = Remap[Tr[c]];
				}
			}
			if (Verts.size() == PB.mesh.vertices.size()) continue;
			PB.mesh.vertices = std::move(Verts);
			for (size_t s = 0; s < Plan.strips.size(); ++s)
			{
				if (Plan.strips[s].body != static_cast<int>(k)) continue;
				for (int& v : Plan.strip_vertices[s]) v = v >= 0 && v < static_cast<int>(Remap.size()) ? Remap[v] : -1;
			}
		}
		for (size_t s = 0; s < Plan.strips.size(); ++s)
			if (Plan.strip_vertices[s][0] < 0 || Plan.strip_vertices[s][1] < 0) throw std::runtime_error("MachLine: a planned wake strip leaves a vertex no triangle uses");

		// The mesh file; CellBase[k] is body k's first cell, VertexBase[k] its first point.
		std::vector<const TriMesh*> Meshes;
		std::vector<int> CellBase, VertexBase;
		{
			int C = 0, Vb = 0;
			for (const auto& PB : Plan.bodies)
			{
				Meshes.push_back(&PB.mesh);
				CellBase.push_back(C);
				VertexBase.push_back(Vb);
				C += static_cast<int>(PB.mesh.triangles.size());
				Vb += static_cast<int>(PB.mesh.vertices.size());
			}
		}
		std::vector<int> CellBody;
		const FString MeshPath = FPaths::Combine(Dir, TEXT("bodies.vtk"));
		if (!WritePolydata(Meshes, MeshPath, CellBody)) throw std::runtime_error("MachLine: could not write the mesh");
		const int NVIn = VertexBase.empty() ? 0 : VertexBase.back() + static_cast<int>(Plan.bodies.back().mesh.vertices.size());

		// The prescribed wake: every planned strip with its two rails, all with
		// the same number of points (the longest routed path's, capped).
		const double Extent = [&]() { aerotelic::Box3 B; for (const auto& PB : Plan.bodies) B.Add(PB.mesh.Bounds()); return B.Diagonal(); }();
		const double Trefftz = Options.wake_length > 0.0 ? Options.wake_length : 20.0 * Extent;
		int K = 2;
		const bool bPrescribed = ML.bTaggedTrailingEdges;
		if (bPrescribed && !Plan.strips.empty())
		{
			for (const tripanel::WakeStrip& S : Plan.strips) K = std::max(K, static_cast<int>(S.a_path.size()));
			K = std::min(K, std::max(2, ML.MaxWakeSegments + 1));
			FString W;
			W.Reserve(static_cast<int32>(Plan.strips.size() * (K * 2 * 48 + 24) + 32));
			W += FString::Printf(TEXT("%d %d\n"), static_cast<int32>(Plan.strips.size()), K);
			for (size_t s = 0; s < Plan.strips.size(); ++s)
			{
				const tripanel::WakeStrip& S = Plan.strips[s];
				const std::array<int, 2>& E = Plan.strip_vertices[s];
				W += FString::Printf(TEXT("%d %d\n"), VertexBase[S.body] + E[0] + 1, VertexBase[S.body] + E[1] + 1);
				for (const Vec3& P : WithPoints(S.a_path, K)) W += FString::Printf(TEXT("%.12g %.12g %.12g\n"), P.x, P.y, P.z);
				for (const Vec3& P : WithPoints(S.b_path, K)) W += FString::Printf(TEXT("%.12g %.12g %.12g\n"), P.x, P.y, P.z);
			}
			if (!FFileHelper::SaveStringToFile(W, *FPaths::Combine(Dir, TEXT("wakes.txt")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM)) throw std::runtime_error("MachLine: could not write the wake file");
		}

		const Vec3& V = FreeStream;
		const Vec3& M = Options.moment_reference;
		FString J;
		J += TEXT("{\n  \"flow\": { \"freestream_velocity\": [") + F(V.x) + TEXT(", ") + F(V.y) + TEXT(", ") + F(V.z) + TEXT("] },\n");
		J += TEXT("  \"geometry\": {\n    \"file\": \"bodies.vtk\",\n");
		if (Options.symmetry_y.has_value()) J += TEXT("    \"mirror_about\": \"xz\",\n");
		J += TEXT("    \"singularity_order\": \"") + ML.SingularityOrder + TEXT("\",\n");
		if (bPrescribed)
		{
			const bool bAny = !Plan.strips.empty();
			J += TEXT("    \"wake_model\": { \"wake_present\": ") + FString(bAny ? TEXT("true") : TEXT("false")) + TEXT(", \"append_wake\": ") + FString(bAny ? TEXT("true") : TEXT("false"))
				+ TEXT(", \"wake_shedding_angle\": ") + F(ML.WakeSheddingAngleDeg) + TEXT(", \"trefftz_distance\": ") + F(Trefftz) + TEXT(", \"N_panels\": ") + FString::FromInt(K - 1)
				+ (bAny ? TEXT(", \"wake_edges_file\": \"wakes.txt\"") : TEXT("")) + TEXT(" },\n");
		}
		else
		{
			J += TEXT("    \"wake_model\": { \"wake_present\": true, \"append_wake\": true, \"wake_shedding_angle\": ") + F(ML.WakeSheddingAngleDeg) + TEXT(", \"trefftz_distance\": ") + F(Trefftz) + TEXT(", \"N_panels\": 1 },\n");
		}
		J += TEXT("    \"reference\": { \"area\": ") + F(Options.reference_area > 0.0 ? Options.reference_area : 1.0) + TEXT(", \"length\": 1.0, \"CG\": [") + F(M.x) + TEXT(", ") + F(M.y) + TEXT(", ") + F(M.z) + TEXT("] }\n  },\n");
		J += TEXT("  \"solver\": { \"formulation\": \"") + ML.Formulation + TEXT("\", \"matrix_solver\": \"") + ML.MatrixSolver + TEXT("\", \"control_point_offset\": ") + F(ML.ControlPointOffset) + TEXT(", \"run_checks\": false },\n");
		J += TEXT("  \"post_processing\": { \"pressure_rules\": { \"incompressible\": true } },\n");
		J += TEXT("  \"output\": { \"verbose\": true, \"body_file\": \"result.vtk\", \"report_file\": \"report.json\" }\n}\n");
		const FString JsonPath = FPaths::Combine(Dir, TEXT("input.json"));
		if (!FFileHelper::SaveStringToFile(J, *JsonPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM)) throw std::runtime_error("MachLine: could not write the input");

		// Run it with the job folder as the working directory (its paths are CWD-relative).
		void* ReadPipe = nullptr; void* WritePipe = nullptr;
		FPlatformProcess::CreatePipe(ReadPipe, WritePipe);
		const double T0 = FPlatformTime::Seconds();
		FProcHandle Proc = FPlatformProcess::CreateProc(*Exe, TEXT("input.json"), false, true, true, nullptr, 0, *Dir, WritePipe, nullptr, WritePipe);
		FString Output;
		if (Proc.IsValid())
		{
			while (FPlatformProcess::IsProcRunning(Proc)) { Output += FPlatformProcess::ReadPipe(ReadPipe); FPlatformProcess::Sleep(0.02f); }
			Output += FPlatformProcess::ReadPipe(ReadPipe);
			FPlatformProcess::CloseProc(Proc);
		}
		FPlatformProcess::ClosePipe(ReadPipe, WritePipe);
		const double Seconds = FPlatformTime::Seconds() - T0;
		UE_LOG(LogAerotelicMachLine, Log, TEXT("machline in %s (%.2f s):\n%s"), *Dir, Seconds, *Output);
		if (!Output.Contains(TEXT("MachLine exited successfully")))
		{
			FString Why;
			TArray<FString> Lines;
			Output.ParseIntoArrayLines(Lines);
			for (const FString& L : Lines) if (L.Contains(TEXT("!!!")) || L.Contains(TEXT("error")) || L.Contains(TEXT("Error"))) { Why = L.TrimStartAndEnd(); break; }
			if (Why.IsEmpty() && Lines.Num()) Why = Lines.Last().TrimStartAndEnd();
			Cleanup.bDelete = false;
			throw std::runtime_error(TCHAR_TO_UTF8(*FString::Printf(TEXT("MachLine failed: %s (files kept in %s)"), *Why, *Dir)));
		}
		int Warnings = 0;
		{
			TArray<FString> Lines;
			Output.ParseIntoArrayLines(Lines);
			for (const FString& L : Lines) if (L.Contains(TEXT("!!!"))) ++Warnings;
		}

		// The report and the body file.
		TSharedPtr<FJsonObject> Report;
		{
			FString Text;
			if (FFileHelper::LoadFileToString(Text, *FPaths::Combine(Dir, TEXT("report.json"))))
			{
				const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Text);
				FJsonSerializer::Deserialize(Reader, Report);
			}
		}
		if (!Report.IsValid()) { Cleanup.bDelete = false; throw std::runtime_error(TCHAR_TO_UTF8(*FString::Printf(TEXT("MachLine: no report.json in %s"), *Dir))); }
		FResultVtk Res;
		FString Err;
		if (!ReadResultVtk(FPaths::Combine(Dir, TEXT("result.vtk")), TEXT("C_p_inc"), TEXT("mu"), Res, Err)) { Cleanup.bDelete = false; throw std::runtime_error(TCHAR_TO_UTF8(*(TEXT("MachLine result: ") + Err))); }
		if (Res.Cell.Num() != static_cast<int32>(CellBody.size()) || Res.Triangles.size() != CellBody.size()) { Cleanup.bDelete = false; throw std::runtime_error(TCHAR_TO_UTF8(*FString::Printf(TEXT("MachLine result: %d Cp cells and %d triangles for %d written"), Res.Cell.Num(), static_cast<int32>(Res.Triangles.size()), static_cast<int32>(CellBody.size())))); }
		const bool bHaveMu = Res.Point.Num() == static_cast<int32>(Res.Points.size()) && Res.Point.Num() >= NVIn;
		auto MuAt = [&](int ResultVertex) -> double { return bHaveMu && ResultVertex >= 0 && ResultVertex < Res.Point.Num() ? Res.Point[ResultVertex] : 0.0; };

		// Into the in-house Solution shape.
		tripanel::Solution Sol;
		Sol.free_stream = FreeStream;
		Sol.bodies.resize(Bodies.size());
		const double VInf2 = VInf * VInf;
		const double SRef = Options.reference_area > 0.0 ? Options.reference_area : 1.0;
		Vec3 FTotal{ 0, 0, 0 }, MTotal{ 0, 0, 0 };
		for (size_t g = 0; g < Plan.bodies.size(); ++g)
		{
			const tripanel::WakePlan::PreparedBody& PB = Plan.bodies[g];
			tripanel::BodyResult& BR = Sol.bodies[KeptIndex[g]];
			BR.name = PB.name;
			BR.mesh = PB.mesh;
			BR.parent = PB.parent;
			BR.cut_at_plane = PB.cut_at_plane;
			BR.dropped_in_plane = PB.dropped_in_plane;
			BR.wake_edges = PB.wake_edges;
			BR.rim_edges = PB.rim_edges;
			BR.centreline_edges = PB.centreline_edges;
			BR.buried_edges = PB.buried_edges;
			BR.routed_edges = PB.routed_edges;
			BR.stopped_edges = PB.stopped_edges;
			BR.notes = PB.notes;
			BR.panels.resize(PB.mesh.triangles.size());
			Vec3 FBody{ 0, 0, 0 }, MBody{ 0, 0, 0 };
			for (size_t t = 0; t < PB.mesh.triangles.size(); ++t)
			{
				const int Cell = CellBase[g] + static_cast<int>(t);
				const auto& Tri = PB.mesh.triangles[t];
				const Vec3& A = PB.mesh.vertices[Tri[0]];
				const Vec3& Bv = PB.mesh.vertices[Tri[1]];
				const Vec3& C = PB.mesh.vertices[Tri[2]];
				tripanel::PanelResult& P = BR.panels[t];
				const Vec3 N2 = aerotelic::Cross(Bv - A, C - A);
				const double Len = aerotelic::Length(N2);
				P.area = 0.5 * Len;
				P.normal = Len > 0.0 ? N2 * (1.0 / Len) : Vec3{ 0, 0, 0 };
				P.centre = (A + Bv + C) * (1.0 / 3.0);
				P.cp = Res.Cell[Cell];
				P.sigma = -aerotelic::Dot(P.normal, V) / VInf;
				// mu: the mean of the panel's own vertices in MachLine's result (its clones at a shedding edge included).
				const auto& RT = Res.Triangles[Cell];
				P.mu = (MuAt(RT[0]) + MuAt(RT[1]) + MuAt(RT[2])) / 3.0;
				// The surface speed from Cp (its direction is not known here): along the stream's tangential part.
				const Vec3 Tang = V - P.normal * aerotelic::Dot(V, P.normal);
				const double TLen = aerotelic::Length(Tang);
				const double Speed = std::sqrt(std::max(0.0, (1.0 - P.cp) * VInf2));
				P.velocity = TLen > 0.0 ? Tang * (Speed / TLen) : Vec3{ 0, 0, 0 };
				const Vec3 dF = P.normal * (-P.cp * P.area);
				FBody += dF;
				MBody += aerotelic::Cross(P.centre - M, dF);
				if (Options.symmetry_y.has_value())
				{
					// the image's share: y components of the force flip, so they cancel; moments about x and z cancel
					const Vec3 dFi{ dF.x, -dF.y, dF.z };
					const Vec3 Ci{ P.centre.x, 2.0 * *Options.symmetry_y - P.centre.y, P.centre.z };
					FBody += dFi;
					MBody += aerotelic::Cross(Ci - M, dFi);
				}
			}
			BR.force_coefficient = FBody * (1.0 / SRef);
			BR.moment_coefficient = MBody * (1.0 / SRef);
			FTotal += FBody;
			MTotal += MBody;
		}
		Sol.force_coefficient = FTotal * (1.0 / SRef);
		Sol.moment_coefficient = MTotal * (1.0 / SRef);

		// The wake strips with the circulation MachLine found: at each end
		// of the shed edge, mu on the upper panel's side less mu on the
		// lower's (the clone MachLine made there carries the other side).
		// Body indices follow the Solution's (the input's), as in-house.
		if (bPrescribed && bHaveMu)
		{
			const double Tol = std::max(1e-12, 1e-7 * Diag);
			auto MuOnSide = [&](int Cell, int GlobalVertex, const Vec3& At, bool& bFound) -> double
			{
				const auto& RT = Res.Triangles[Cell];
				for (int k = 0; k < 3; ++k)
				{
					const int Rv = RT[k];
					if (Rv == GlobalVertex || (Rv >= NVIn && Rv < static_cast<int>(Res.Points.size()) && aerotelic::Length(Res.Points[Rv] - At) <= Tol)) { bFound = true; return MuAt(Rv); }
				}
				bFound = false;
				return 0.0;
			};
			for (size_t s = 0; s < Plan.strips.size(); ++s)
			{
				tripanel::WakeStrip W = Plan.strips[s];
				const int k = W.body;
				const tripanel::WakePlan::PreparedBody& PB = Plan.bodies[k];
				const std::array<int, 2>& E = Plan.strip_vertices[s];
				const int CellU = CellBase[k] + (W.upper - PB.first_panel), CellL = CellBase[k] + (W.lower - PB.first_panel);
				double Gamma = 0.0;
				int Ends = 0;
				for (int e = 0; e < 2; ++e)
				{
					bool bU = false, bL = false;
					const double MuU = MuOnSide(CellU, VertexBase[k] + E[e], PB.mesh.vertices[E[e]], bU);
					const double MuL = MuOnSide(CellL, VertexBase[k] + E[e], PB.mesh.vertices[E[e]], bL);
					if (bU && bL) { Gamma += MuU - MuL; ++Ends; }
				}
				W.mu = Ends > 0 ? Gamma / Ends : 0.0;
				W.body = KeptIndex[k];
				// panel indices in the Solution's numbering: this body's first panel is the sum of the kept bodies' before it
				Sol.wakes.push_back(W);
			}
			{
				Vec3 LHat;
				if (Options.lift_direction) LHat = aerotelic::Normalized(*Options.lift_direction);
				else LHat = Up;
				double Lift = 0.0;
				for (const tripanel::WakeStrip& W : Sol.wakes)
				{
					const Vec3 dl = W.corners[0] - W.corners[1]; // b - a: the strip's normal is d x dl
					Lift += W.mu * aerotelic::Dot(aerotelic::Cross(D, dl), LHat);
					if (Options.symmetry_y.has_value())
					{
						const Vec3 dli{ -dl.x, dl.y, -dl.z }; // the image strip, oriented with its mirrored normal
						Lift += W.mu * aerotelic::Dot(aerotelic::Cross(D, dli), LHat);
					}
				}
				if (!Sol.wakes.empty()) Sol.lift_from_wake = 2.0 / (VInf * SRef) * Lift;
			}
		}

		// Solver statistics from the report.
		const TSharedPtr<FJsonObject> SR = Report->HasTypedField<EJson::Object>(TEXT("solver_results")) ? Report->GetObjectField(TEXT("solver_results")) : nullptr;
		Sol.unknowns = static_cast<int>(NumberIn(SR, TEXT("system_dimension"), 0.0));
		Sol.iterations = static_cast<int>(NumberIn(SR, TEXT("iterations"), 0.0));
		Sol.direct = Sol.iterations == 0;
		if (SR.IsValid() && SR->HasTypedField<EJson::Object>(TEXT("residual"))) Sol.residual = NumberIn(SR->GetObjectField(TEXT("residual")), TEXT("norm"), 0.0);
		if (SR.IsValid() && SR->HasTypedField<EJson::Object>(TEXT("timing"))) Sol.seconds_solve = NumberIn(SR->GetObjectField(TEXT("timing")), TEXT("matrix_solver"), 0.0);
		Sol.seconds_influence = Seconds - Sol.seconds_solve;
		const TSharedPtr<FJsonObject> MI = Report->HasTypedField<EJson::Object>(TEXT("mesh_info")) ? Report->GetObjectField(TEXT("mesh_info")) : nullptr;
		const int NWakePanels = static_cast<int>(NumberIn(MI, TEXT("N_wake_panels"), 0.0));
		Sol.notes.push_back(TCHAR_TO_UTF8(*FString::Printf(TEXT("MachLine (%s, %s singularities): %d unknowns, %d wake panels, %s %d iterations, residual %.1e, %.2f s; forces from the incompressible pressure rule over S_ref %.4g%s"),
			*ML.Formulation, *ML.SingularityOrder, Sol.unknowns, NWakePanels, *ML.MatrixSolver, Sol.iterations, Sol.residual, Seconds, SRef,
			Warnings > 0 ? *FString::Printf(TEXT("; %d warning(s) in its log"), Warnings) : TEXT(""))));
		if (bPrescribed)
		{
			int Routed = 0, Stopped = 0;
			for (const auto& PB : Plan.bodies) { Routed += PB.routed_edges; Stopped += PB.stopped_edges; }
			Sol.notes.push_back(TCHAR_TO_UTF8(*FString::Printf(TEXT("MachLine wake prescribed from the tagged trailing edges as the in-house solver plans it: %d strip(s), %d routed around a body downstream, %d stopped short, sheets of %d points; %d shedding-edge triangle pair(s) written lower side first for MachLine's top/bottom convention%s"),
				static_cast<int32>(Plan.strips.size()), Routed, Stopped, Plan.strips.empty() ? 0 : K, Swapped,
				Conflicts > 0 ? *FString::Printf(TEXT(" (%d pair(s) could not be, a triangle on two shedding edges)"), Conflicts) : TEXT(""))));
		}
		else
		{
			Sol.notes.push_back(TCHAR_TO_UTF8(*FString::Printf(TEXT("MachLine wake by its own rule: every edge whose panel normals differ by more than %.0f degrees with a panel facing downstream, sheets straight along the stream; no wake-circulation lift check"), ML.WakeSheddingAngleDeg)));
		}
		// MachLine's own totals, for the record (its moments are over l_ref = 1 and not S_ref; ours are over S_ref).
		if (Report->HasTypedField<EJson::Object>(TEXT("total_forces")))
		{
			const TSharedPtr<FJsonObject> TF = Report->GetObjectField(TEXT("total_forces"));
			Sol.notes.push_back(TCHAR_TO_UTF8(*FString::Printf(TEXT("MachLine's own force coefficients: Cx %.4f Cy %.4f Cz %.4f"), NumberIn(TF, TEXT("Cx"), 0.0), NumberIn(TF, TEXT("Cy"), 0.0), NumberIn(TF, TEXT("Cz"), 0.0))));
		}
		for (size_t g = 0; g < Plan.bodies.size(); ++g)
		{
			if (Plan.bodies[g].cut_at_plane) Sol.notes.push_back(Plan.bodies[g].name + ": cut at the symmetry plane, the y >= 0 side given to MachLine with its mirror");
			for (const std::string& N : Plan.bodies[g].notes) Sol.notes.push_back(N);
		}
		for (size_t b = 0; b < Bodies.size(); ++b)
		{
			if (Sol.bodies[b].panels.empty())
			{
				Sol.bodies[b].name = Bodies[b].name;
				Sol.bodies[b].notes.push_back("on the y < 0 side of the symmetry plane: represented by the image");
			}
		}
		return Sol;
	}
}
