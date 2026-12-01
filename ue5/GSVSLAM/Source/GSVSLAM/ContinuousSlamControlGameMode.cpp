#include "ContinuousSlamControlGameMode.h"
#include "ContinuousSlamRecorderComponent.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/DirectionalLight.h"
#include "Engine/PointLight.h"
#include "Engine/SkyLight.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformMisc.h"
#include "HAL/PlatformTime.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInterface.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

namespace {
bool IntegerField(const TSharedPtr<FJsonObject>& Config,const TCHAR* Key,int32& Result) {
    double Number=0;
    if (!Config->TryGetNumberField(Key,Number) || !FMath::IsFinite(Number)
        || Number<1 || Number>100000 || Number!=FMath::FloorToDouble(Number)) return false;
    Result=static_cast<int32>(Number); return true;
}
}

AContinuousSlamControlGameMode::AContinuousSlamControlGameMode() {
    DefaultPawnClass=nullptr;
    PrimaryActorTick.bCanEverTick=true;
    PrimaryActorTick.TickGroup=TG_PrePhysics;
}

void AContinuousSlamControlGameMode::BeginPlay() {
    Super::BeginPlay();
    FString ConfigPath;
    // URL selection alone has no side effects. The separate command-line opt-in
    // is mandatory; this mode does not modify a map or any existing assets.
    if (!FParse::Value(FCommandLine::Get(),TEXT("SITPContinuousControl="),ConfigPath)) return;
    BeginWall=FPlatformTime::Seconds();
    BeginSimulation=GetWorld()->GetTimeSeconds();
    FString Text;
    if (ConfigPath.IsEmpty() || !GetWorld()->IsGameWorld()
        || !FFileHelper::LoadFileToString(Text,*ConfigPath) || Text.Len()>1024*1024
        || !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Config)
        || !Config.IsValid() || !Config->TryGetStringField(TEXT("new_root"),NewRoot)
        || FPaths::IsRelative(NewRoot) || !ConfigureRoute() || !BuildControlScene()) { Finish(2); return; }
    Armed=true;
    if (ResearchMode) {
        // Set process-local fixture controls directly. Quoted ExecCmds can be
        // mangled by Windows argument layers; read back effective values.
        auto* FPS=IConsoleManager::Get().FindConsoleVariable(TEXT("t.MaxFPS"));
        auto* Idle=IConsoleManager::Get().FindConsoleVariable(TEXT("t.IdleWhenNotForeground"));
        auto* VSync=IConsoleManager::Get().FindConsoleVariable(TEXT("r.VSync"));
        if (!FPS || !Idle || !VSync) { Finish(2); return; }
        FPS->Set(120.0f,ECVF_SetByCode); Idle->Set(0,ECVF_SetByCode); VSync->Set(0,ECVF_SetByCode);
        if (FPS->GetFloat()!=120 || Idle->GetInt()!=0 || VSync->GetInt()!=0) { Finish(2); return; }
        UE_LOG(LogTemp,Display,TEXT("SITP research route %s armed; verified MaxFPS=120 Idle=0 VSync=0; nominal 300 attempts at 10 Hz."),*RouteName);
    } else UE_LOG(LogTemp,Display,TEXT("SITP continuous primitive control armed; center wall optical depth is 200 cm."));
}

bool AContinuousSlamControlGameMode::ConfigureRoute() {
    if (!Config->HasField(TEXT("route"))) return true;
    if (!Config->TryGetStringField(TEXT("route"),RouteName)
        || RouteName.Len()!=FCString::Strlen(*RouteName)) return false;
    FTCHARToUTF8 Name(*RouteName);
    if (!ContinuousSlam::ParseResearchRoute(Name.Get(),Route)) return false;
    ResearchMode=true; WatchdogSeconds=75; return true;
}

bool AContinuousSlamControlGameMode::BuildControlScene() {
    UStaticMesh* Cube=LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube"));
    UMaterialInterface* Grid=LoadObject<UMaterialInterface>(nullptr,
        TEXT("/Engine/EngineMaterials/WorldGridMaterial.WorldGridMaterial"));
    if (!Cube || !Grid) return false;
    auto Box=[&](FVector Center,FVector Scale,bool UseGrid)->bool {
        auto* Actor=GetWorld()->SpawnActor<AStaticMeshActor>(Center,FRotator::ZeroRotator);
        if (!Actor) return false;
        auto* Mesh=Actor->GetStaticMeshComponent();
        Mesh->SetMobility(EComponentMobility::Movable);
        Mesh->SetStaticMesh(Cube); Mesh->SetWorldScale3D(Scale);
        Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        if (UseGrid) Mesh->SetMaterial(0,Grid);
        Mesh->SetMobility(EComponentMobility::Static);
        return true;
    };
    // UE cube side=100 cm. Wall front is exactly X=200 cm, normal to +X.
    // The legacy smoke keeps camera X=0; lateral/vertical translation leaves optical-axis
    // center depth at 200 cm. All distractors stay outside the center-ray path.
    if (!Box(FVector(201,0,160),FVector(.02,16,8),true)
        || !Box(FVector(50,0,-5),FVector(14,16,.1),true)) return false;
    for(int32 I=0;I<7;++I) {
        const double Y=I%2==0?(-115-I*9):(115+I*9);
        if (!Box(FVector(90+I*13,Y,65+I*17),FVector(.22+.04*I,.25,.35+.05*I),I%2==0)) return false;
    }
    // Additional wall-relative discontinuities, away from center, give observable
    // parallax without borrowing external textures or scene assets.
    if (!Box(FVector(165,-80,270),FVector(.25,.25,.25),false)
        || !Box(FVector(145,95,35),FVector(.3,.3,.4),false)) return false;
    auto* Sun=GetWorld()->SpawnActor<ADirectionalLight>();
    auto* Sky=GetWorld()->SpawnActor<ASkyLight>();
    auto* Fill=GetWorld()->SpawnActor<APointLight>(FVector(0,-180,270),FRotator::ZeroRotator);
    if (!Sun || !Sky || !Fill) return false;
    Sun->GetLightComponent()->SetMobility(EComponentMobility::Movable);
    Sun->SetActorRotation(FRotator(-25,-20,0));
    Sun->GetLightComponent()->SetIntensity(5.0f);
    Sky->GetLightComponent()->SetMobility(EComponentMobility::Movable);
    Sky->GetLightComponent()->SetIntensity(1.0f);
    Sky->GetLightComponent()->RecaptureSky();
    Fill->GetLightComponent()->SetMobility(EComponentMobility::Movable);
    Fill->GetLightComponent()->SetIntensity(3000.0f);
    ControlCamera=GetWorld()->SpawnActor<ACameraActor>(FVector(0,0,150),FRotator::ZeroRotator);
    if (!ControlCamera) return false;
    ControlCamera->GetCameraComponent()->SetFieldOfView(90);
    ControlCamera->SetActorEnableCollision(false);
    // CameraActor's editor proxy has no runtime geometry. No pawn is spawned.
    Recorder=NewObject<UContinuousSlamRecorderComponent>(ControlCamera);
    if (!Recorder) return false;
    ControlCamera->AddInstanceComponent(Recorder);
    Recorder->RegisterComponent();
    Recorder->AddTickPrerequisiteActor(this);
    return true;
}

bool AContinuousSlamControlGameMode::StartCapture() {
    FString Sequence,Attempt,Commit,Scene;
    int32 Slots=0,Width=0,Height=0; double Hz=0;
    if (!Config->TryGetStringField(TEXT("sequence_id"),Sequence)
        || !Config->TryGetStringField(TEXT("attempt_id"),Attempt)
        || !Config->TryGetStringField(TEXT("producer_commit"),Commit)
        || !Config->TryGetStringField(TEXT("scene_sha256"),Scene)
        || !IntegerField(Config,TEXT("slots"),Slots)
        || !IntegerField(Config,TEXT("width"),Width)
        || !IntegerField(Config,TEXT("height"),Height)
        || !Config->TryGetNumberField(TEXT("hz"),Hz) || !FMath::IsFinite(Hz)
        || Hz<=0 || Hz>1000) return false;
    if (ResearchMode) {
        if (!Sequence.Equals(RouteName,ESearchCase::CaseSensitive)
            || Slots!=300 || Hz!=10 || Width!=640 || Height!=480) return false;
        RouteStartSimulation=GetWorld()->GetTimeSeconds();
        // Privileged route phase stays in the private engine log, never input.
        UE_LOG(LogTemp,Display,TEXT("SITP route origin route=%s t_sim_s=%.17g wall_s=%.17g"),
            *RouteName,RouteStartSimulation,FPlatformTime::Seconds());
    } else if (Slots/Hz>25) return false;
    return Recorder->StartContinuous(ControlCamera->GetCameraComponent(),NewRoot,
        Sequence,Attempt,Commit,Scene,Slots,static_cast<float>(Hz),Width,Height);
}

void AContinuousSlamControlGameMode::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    if (!Armed || Exiting) return;
    if (FPlatformTime::Seconds()-BeginWall>=WatchdogSeconds) { Finish(3); return; }
    if (!IsValid(ControlCamera) || !IsValid(Recorder)) { Finish(2); return; }
    // Actual world simulation time drives continuous motion; the recorder samples
    // its own observed wall clock, never this path parameter or a nominal frame ID.
    const double Elapsed=GetWorld()->GetTimeSeconds()-BeginSimulation;
    if (ResearchMode) {
        ContinuousSlam::RoutePose Pose;
        if (!ContinuousSlam::ResearchPose(Route,Started?GetWorld()->GetTimeSeconds()-RouteStartSimulation:0,Pose)) {
            Finish(2); return;
        }
        ControlCamera->SetActorLocation(FVector(Pose.X,Pose.Y,Pose.Z));
        ControlCamera->SetActorRotation(FRotator(0,Pose.Yaw,0));
    } else {
        ControlCamera->SetActorLocation(FVector(0,35*FMath::Sin(.8*Elapsed),150+15*FMath::Sin(.47*Elapsed)));
        ControlCamera->SetActorRotation(FRotator::ZeroRotator);
    }
    if (!Started && Elapsed>=.5) {
        if (!StartCapture()) { Finish(2); return; }
        Started=true;
    }
    if (Started && Recorder->IsCaptureComplete()) Finish(0);
    else if (Started && !Recorder->IsRecording()) Finish(4);
}

void AContinuousSlamControlGameMode::Finish(uint8 Status) {
    if (Exiting) return;
    Exiting=true; Armed=false;
    if (Recorder) Recorder->StopContinuous();
    UE_LOG(LogTemp,Display,TEXT("SITP continuous primitive control exit status %u; existing output retained."),Status);
    // The editor/game main loop can overwrite a deferred nonzero Windows quit
    // code. Streams are already explicitly closed; force failure status only.
    FPlatformMisc::RequestExitWithStatus(Status!=0,Status);
}

void AContinuousSlamControlGameMode::EndPlay(const EEndPlayReason::Type Reason) {
    if (Recorder) Recorder->StopContinuous();
    Super::EndPlay(Reason);
}
