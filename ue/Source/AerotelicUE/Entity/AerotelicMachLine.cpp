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

#include "aerotelic/mesh_cut.hpp"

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

		// Legacy VTK 3.0 polydata, one shared point list, triangles only, no data: what MachLine's reader wants.
		bool WritePolydata(const std::vector<tripanel::Body>& Bodies, const FString& Path, std::vector<int>& OutCellBody)
		{
			FString T;
			size_t NV = 0, NT = 0;
			for (const tripanel::Body& B : Bodies) { NV += B.mesh.vertices.size(); NT += B.mesh.triangles.size(); }
			T.Reserve(static_cast<int32>(NV * 60 + NT * 24 + 200));
			T += TEXT("# vtk DataFile Version 3.0\nAerotelic bodies for MachLine\nASCII\nDATASET POLYDATA\n");
			T += FString::Printf(TEXT("POINTS %d float\n"), static_cast<int32>(NV));
			for (const tripanel::Body& B : Bodies)
				for (const Vec3& P : B.mesh.vertices) T += FString::Printf(TEXT("%.10g %.10g %.10g\n"), P.x, P.y, P.z);
			T += FString::Printf(TEXT("POLYGONS %d %d\n"), static_cast<int32>(NT), static_cast<int32>(4 * NT));
			OutCellBody.clear();
			OutCellBody.reserve(NT);
			int Base = 0;
			for (size_t b = 0; b < Bodies.size(); ++b)
			{
				for (const auto& Tri : Bodies[b].mesh.triangles)
				{
					T += FString::Printf(TEXT("3 %d %d %d\n"), Tri[0] + Base, Tri[1] + Base, Tri[2] + Base);
					OutCellBody.push_back(static_cast<int>(b));
				}
				Base += static_cast<int>(Bodies[b].mesh.vertices.size());
			}
			return FFileHelper::SaveStringToFile(T, *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
		}

		// The body VTK back: one named CELL_DATA scalar and one POINT_DATA scalar (both optional).
		bool ReadBodyVtk(const FString& Path, const FString& CellScalar, TArray<double>& OutCell, const FString& PointScalar, TArray<double>& OutPoint, FString& OutError)
		{
			TArray<FString> Lines;
			if (!FFileHelper::LoadFileToStringArray(Lines, *Path)) { OutError = TEXT("could not read ") + Path; return false; }
			int32 NCells = 0, NPoints = 0;
			bool bInCell = false, bInPoint = false;
			for (int32 i = 0; i < Lines.Num(); ++i)
			{
				const FString& L = Lines[i];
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
				TArray<double>& Out = bWantCell ? OutCell : OutPoint;
				Out.Reset(N);
				int32 j = i + 1;
				if (j < Lines.Num() && Lines[j].StartsWith(TEXT("LOOKUP_TABLE"))) ++j;
				while (Out.Num() < N && j < Lines.Num())
				{
					TArray<FString> Vals;
					Lines[j].ParseIntoArrayWS(Vals);
					for (const FString& V : Vals) { if (Out.Num() < N) Out.Add(FCString::Atod(*V)); }
					++j;
				}
				if (Out.Num() != N) { OutError = FString::Printf(TEXT("%s: %d of %d values"), *Parts[1], Out.Num(), N); return false; }
			}
			return true;
		}

		double NumberIn(const TSharedPtr<FJsonObject>& O, const TCHAR* Field, double Default)
		{
			double V = Default;
			if (O.IsValid() && O->HasTypedField<EJson::Number>(Field)) O->TryGetNumberField(Field, V);
			return V;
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

	tripanel::Solution Solve(const std::vector<tripanel::Body>& Bodies, const Vec3& FreeStream, const tripanel::Options& Options, const FOptions& ML)
	{
		const FString Exe = FindExecutable();
		if (Exe.IsEmpty()) { FString Why; IsAvailable(Why); throw std::runtime_error(TCHAR_TO_UTF8(*Why)); }
		if (Bodies.empty()) throw std::invalid_argument("MachLine: no bodies");

		// The job folder, dot-free, and the process's CWD.
		const bool bOwnDir = ML.JobDir.IsEmpty();
		const FString Dir = bOwnDir ? DotFreeTempDir() : FPaths::ConvertRelativePathToFull(ML.JobDir);
		IFileManager::Get().MakeDirectory(*Dir, true);
		struct FCleanup { FString Dir; bool bDelete; ~FCleanup() { if (bDelete) IFileManager::Get().DeleteDirectory(*Dir, false, true); } } Cleanup{ Dir, bOwnDir && !ML.bKeepJob && !FPlatformMisc::GetEnvironmentVariable(TEXT("AEROTELIC_MACHLINE_KEEP")).Len() };

		// The bodies as the in-house solver prepares them for a plane (tri_panel.cpp):
		// vertices a whisker off the plane snapped onto it, a straddling body cut
		// there and its y >= plane side kept, triangles lying in the plane left
		// out (the image closes the body), a body wholly on the other side
		// dropped. `Parent` maps each kept triangle back to the input's, for the
		// shares' masks.
		std::vector<tripanel::Body> Given;
		std::vector<int> GivenIndex;                // Given -> Bodies
		std::vector<std::vector<int>> GivenParent;  // per Given body, kept triangle -> input triangle
		std::vector<std::string> PrepNotes;
		const double Diag = [&]() { aerotelic::Box3 B; for (const auto& G : Bodies) B.Add(G.mesh.Bounds()); return B.Diagonal(); }();
		const double Tiny = std::max(1e-12, 1e-9 * Diag);
		for (size_t b = 0; b < Bodies.size(); ++b)
		{
			TriMesh Mesh = Bodies[b].mesh;
			std::vector<int> Parent(Mesh.triangles.size());
			for (size_t i = 0; i < Parent.size(); ++i) Parent[i] = static_cast<int>(i);
			if (Options.symmetry_y.has_value())
			{
				const double Y0 = *Options.symmetry_y;
				const double Snap = std::max(Tiny, 1e-5 * Diag);
				for (Vec3& Vt : Mesh.vertices) if (Vt.y != Y0 && std::fabs(Vt.y - Y0) <= Snap) Vt.y = Y0;
				double YMin = 1e300, YMax = -1e300;
				for (const Vec3& Vt : Mesh.vertices) { YMin = std::min(YMin, Vt.y); YMax = std::max(YMax, Vt.y); }
				if (YMin < Y0 - Tiny && YMax > Y0 + Tiny)
				{
					aerotelic::Plane Pl;
					Pl.normal = { 0.0, 1.0, 0.0 };
					Pl.offset = Y0;
					std::vector<int> CutParent;
					TriMesh Cut = aerotelic::CutMeshByPlanes(Mesh, { Pl }, Tiny, &CutParent);
					TriMesh Half;
					Half.vertices = Cut.vertices;
					std::vector<int> HalfParent;
					for (size_t t = 0; t < Cut.triangles.size(); ++t)
					{
						const auto& Tr = Cut.triangles[t];
						const double Cy = (Cut.vertices[Tr[0]].y + Cut.vertices[Tr[1]].y + Cut.vertices[Tr[2]].y) / 3.0 - Y0;
						if (Cy < -Tiny) continue;
						Half.triangles.push_back(Tr);
						HalfParent.push_back(Parent[CutParent[t]]);
					}
					Mesh = std::move(Half);
					Parent = std::move(HalfParent);
					PrepNotes.push_back(Bodies[b].name + ": cut at the symmetry plane, the y >= 0 side given to MachLine with its mirror");
				}
				else if (YMax <= Y0 + Tiny)
				{
					continue;   // wholly on the other side: the image shows it
				}
				{
					TriMesh Kept;
					Kept.vertices = Mesh.vertices;
					std::vector<int> KeptParent;
					for (size_t t = 0; t < Mesh.triangles.size(); ++t)
					{
						const auto& Tr = Mesh.triangles[t];
						bool bInPlane = true;
						for (int k = 0; k < 3 && bInPlane; ++k) bInPlane = std::fabs(Mesh.vertices[Tr[k]].y - Y0) <= Tiny;
						if (bInPlane) continue;
						Kept.triangles.push_back(Tr);
						KeptParent.push_back(Parent[t]);
					}
					Mesh = std::move(Kept);
					Parent = std::move(KeptParent);
				}
				if (Mesh.triangles.empty()) continue;
				// Drop vertices no kept triangle uses (the other half's), re-indexing.
				std::vector<int> Remap(Mesh.vertices.size(), -1);
				TriMesh Compact;
				for (auto& Tr : Mesh.triangles)
				{
					for (int k = 0; k < 3; ++k)
					{
						if (Remap[Tr[k]] < 0) { Remap[Tr[k]] = static_cast<int>(Compact.vertices.size()); Compact.vertices.push_back(Mesh.vertices[Tr[k]]); }
						Tr[k] = Remap[Tr[k]];
					}
					Compact.triangles.push_back(Tr);
				}
				Mesh = std::move(Compact);
			}
			tripanel::Body G = Bodies[b];
			G.mesh = std::move(Mesh);
			Given.push_back(std::move(G));
			GivenIndex.push_back(static_cast<int>(b));
			GivenParent.push_back(std::move(Parent));
		}
		if (Given.empty()) throw std::runtime_error("MachLine: no body on the kept side of the symmetry plane");

		std::vector<int> CellBody;
		const FString MeshPath = FPaths::Combine(Dir, TEXT("bodies.vtk"));
		if (!WritePolydata(Given, MeshPath, CellBody)) throw std::runtime_error("MachLine: could not write the mesh");

		const double Extent = [&]() { aerotelic::Box3 B; for (const auto& G : Given) B.Add(G.mesh.Bounds()); return B.Diagonal(); }();
		const double Trefftz = Options.wake_length > 0.0 ? Options.wake_length : 20.0 * Extent;
		const Vec3& V = FreeStream;
		const Vec3& M = Options.moment_reference;
		FString J;
		J += TEXT("{\n  \"flow\": { \"freestream_velocity\": [") + F(V.x) + TEXT(", ") + F(V.y) + TEXT(", ") + F(V.z) + TEXT("] },\n");
		J += TEXT("  \"geometry\": {\n    \"file\": \"bodies.vtk\",\n");
		if (Options.symmetry_y.has_value()) J += TEXT("    \"mirror_about\": \"xz\",\n");
		J += TEXT("    \"singularity_order\": \"") + ML.SingularityOrder + TEXT("\",\n");
		J += TEXT("    \"wake_model\": { \"wake_present\": true, \"append_wake\": true, \"wake_shedding_angle\": ") + F(ML.WakeSheddingAngleDeg) + TEXT(", \"trefftz_distance\": ") + F(Trefftz) + TEXT(", \"N_panels\": 1 },\n");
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
		TArray<double> Cp, Mu;
		FString Err;
		if (!ReadBodyVtk(FPaths::Combine(Dir, TEXT("result.vtk")), TEXT("C_p_inc"), Cp, TEXT("mu"), Mu, Err)) { Cleanup.bDelete = false; throw std::runtime_error(TCHAR_TO_UTF8(*(TEXT("MachLine result: ") + Err))); }
		if (Cp.Num() != static_cast<int32>(CellBody.size())) { Cleanup.bDelete = false; throw std::runtime_error(TCHAR_TO_UTF8(*FString::Printf(TEXT("MachLine result: %d Cp cells for %d triangles"), Cp.Num(), static_cast<int32>(CellBody.size())))); }

		// Into the in-house Solution shape.
		tripanel::Solution Sol;
		Sol.free_stream = FreeStream;
		Sol.bodies.resize(Bodies.size());
		const double VInf2 = aerotelic::Dot(V, V);
		const double SRef = Options.reference_area > 0.0 ? Options.reference_area : 1.0;
		int Cell = 0;
		Vec3 FTotal{ 0, 0, 0 }, MTotal{ 0, 0, 0 };
		int VertexBase = 0;
		for (size_t g = 0; g < Given.size(); ++g)
		{
			tripanel::BodyResult& BR = Sol.bodies[GivenIndex[g]];
			const tripanel::Body& B = Given[g];
			BR.name = B.name;
			BR.mesh = B.mesh;
			BR.parent = GivenParent[g];
			BR.cut_at_plane = Options.symmetry_y.has_value() && B.mesh.triangles.size() != Bodies[GivenIndex[g]].mesh.triangles.size();
			BR.panels.resize(B.mesh.triangles.size());
			Vec3 FBody{ 0, 0, 0 }, MBody{ 0, 0, 0 };
			for (size_t t = 0; t < B.mesh.triangles.size(); ++t, ++Cell)
			{
				const auto& Tri = B.mesh.triangles[t];
				const Vec3& A = B.mesh.vertices[Tri[0]];
				const Vec3& Bv = B.mesh.vertices[Tri[1]];
				const Vec3& C = B.mesh.vertices[Tri[2]];
				tripanel::PanelResult& P = BR.panels[t];
				const Vec3 N2 = aerotelic::Cross(Bv - A, C - A);
				const double Len = aerotelic::Length(N2);
				P.area = 0.5 * Len;
				P.normal = Len > 0.0 ? N2 * (1.0 / Len) : Vec3{ 0, 0, 0 };
				P.centre = (A + Bv + C) * (1.0 / 3.0);
				P.cp = Cp[Cell];
				P.sigma = -aerotelic::Dot(P.normal, V) / (VInf2 > 0.0 ? std::sqrt(VInf2) : 1.0);
				if (Mu.Num() >= VertexBase + static_cast<int32>(B.mesh.vertices.size()))
					P.mu = (Mu[VertexBase + Tri[0]] + Mu[VertexBase + Tri[1]] + Mu[VertexBase + Tri[2]]) / 3.0;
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
			VertexBase += static_cast<int>(B.mesh.vertices.size());
			BR.force_coefficient = FBody * (1.0 / SRef);
			BR.moment_coefficient = MBody * (1.0 / SRef);
			FTotal += FBody;
			MTotal += MBody;
		}
		Sol.force_coefficient = FTotal * (1.0 / SRef);
		Sol.moment_coefficient = MTotal * (1.0 / SRef);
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
		Sol.notes.push_back(TCHAR_TO_UTF8(*FString::Printf(TEXT("MachLine (%s, %s singularities): %d unknowns, %d wake panels, GMRES %d iterations, residual %.1e, %.2f s; forces from the incompressible pressure rule over S_ref %.4g; no wake-circulation lift check"),
			*ML.Formulation, *ML.SingularityOrder, Sol.unknowns, NWakePanels, Sol.iterations, Sol.residual, Seconds, SRef)));
		// MachLine's own totals, for the record (its moments are over l_ref = 1 and not S_ref; ours are over S_ref).
		if (Report->HasTypedField<EJson::Object>(TEXT("total_forces")))
		{
			const TSharedPtr<FJsonObject> TF = Report->GetObjectField(TEXT("total_forces"));
			Sol.notes.push_back(TCHAR_TO_UTF8(*FString::Printf(TEXT("MachLine's own force coefficients: Cx %.4f Cy %.4f Cz %.4f"), NumberIn(TF, TEXT("Cx"), 0.0), NumberIn(TF, TEXT("Cy"), 0.0), NumberIn(TF, TEXT("Cz"), 0.0))));
		}
		for (const std::string& N : PrepNotes) Sol.notes.push_back(N);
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
