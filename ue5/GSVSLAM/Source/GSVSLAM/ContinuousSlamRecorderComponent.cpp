#include "ContinuousSlamRecorderComponent.h"
#include "ContinuousSlamWindowsHash.h"
#include "Camera/CameraComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "IImageWrapper.h"
#include "IImageWrapperModule.h"
#include "Math/PerspectiveMatrix.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Modules/ModuleManager.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "Policies/CondensedJsonPrintPolicy.h"
#include "Dom/JsonObject.h"
#include "RenderingThread.h"
#include "TextureResource.h"
THIRD_PARTY_INCLUDES_START
#include "png.h"
THIRD_PARTY_INCLUDES_END
#if PLATFORM_WINDOWS
#include "Windows/WindowsHWrapper.h"
#endif

namespace {
using FObject=TSharedPtr<FJsonObject>;
FObject Object() { return MakeShared<FJsonObject>(); }
void Null(FObject O,const TCHAR* Key) { O->SetField(Key,MakeShared<FJsonValueNull>()); }
bool Write(FArchive* Stream,const void* Data,int64 Size) {
    if (!Stream || Size<0) return false;
    Stream->Serialize(const_cast<void*>(Data),Size); Stream->Flush(); return !Stream->IsError();
}
bool Json(FArchive* Stream,FObject O) {
    FString Text;
    auto Writer=TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&Text);
    if (!FJsonSerializer::Serialize(O.ToSharedRef(),Writer)) return false;
    Text+=TEXT("\n"); FTCHARToUTF8 Bytes(*Text);
    return Write(Stream,Bytes.Get(),Bytes.Length());
}
TUniquePtr<FArchive> NewFile(const FString& Path) {
    return TUniquePtr<FArchive>(IFileManager::Get().CreateFileWriter(*Path,FILEWRITE_NoReplaceExisting));
}
bool SaveJson(const FString& Path,FObject O) {
    auto File=NewFile(Path); return File && Json(File.Get(),O) && File->Close();
}
bool Hash(const void* Data,int64 Size,FString& Out) {
    if (Size<0 || Size>MAX_uint32) return false;
    unsigned char Signature[32];
    if (!ContinuousSlam::WindowsSHA256(Data,static_cast<size_t>(Size),Signature)) return false;
    Out=BytesToHex(Signature,32).ToLower(); return Out.Len()==64;
}
bool FileHash(const FString& Path,FString& Out) {
    TArray<uint8> Data;
    return FFileHelper::LoadFileToArray(Data,*Path) && Hash(Data.GetData(),Data.Num(),Out);
}
bool Identifier(const FString& Value) {
    if (Value.IsEmpty() || Value.Len()>128 || !FChar::IsAlnum(Value[0])) return false;
    for(TCHAR C:Value) if (!(C<128 && (FChar::IsAlnum(C)||C=='_'||C=='-'))) return false;
    return true;
}
bool Hex(const FString& Value,int Length) {
    if (Value.Len()!=Length) return false;
    for(TCHAR C:Value) if (!((C>='0'&&C<='9')||(C>='a'&&C<='f'))) return false;
    return true;
}
// Conservative Windows implementation: reject every existing reparse ancestor.
// CreateDirectory is exclusive. No recursive mkdir, no cleanup or overwrite.
bool SafeDirectory(const FString& Path,bool Create) {
#if PLATFORM_WINDOWS
    FString Current=Path; Current.ReplaceInline(TEXT("/"),TEXT("\\"));
    if (Current.Len()<4 || Current[1]!=':' || Current[2]!='\\' || Current.Contains(TEXT(".."))) return false;
    for(int32 I=3;I<Current.Len();++I) if (Current[I]==':' || Current[I]=='*' || Current[I]=='?') return false;
    TArray<FString> Parts; Current.ParseIntoArray(Parts,TEXT("\\"),true);
    for(int32 I=1;I<Parts.Num();++I)
        if (Parts[I].EndsWith(TEXT(".")) || Parts[I].EndsWith(TEXT(" "))) return false;
    FString Parent=Create?FPaths::GetPath(Current):Current;
    while(Parent.Len()>3) {
        const DWORD Attr=GetFileAttributesW(*Parent);
        if (Attr==INVALID_FILE_ATTRIBUTES || (Attr&FILE_ATTRIBUTE_REPARSE_POINT) || !(Attr&FILE_ATTRIBUTE_DIRECTORY)) return false;
        const FString Next=FPaths::GetPath(Parent);
        if (Next==Parent) return false;
        Parent=Next;
    }
    if (!Create) return true;
    return CreateDirectoryW(*Current,nullptr)!=0;
#else
    return false;
#endif
}
TArray<TSharedPtr<FJsonValue>> Numbers(const double* Values,int32 Count) {
    TArray<TSharedPtr<FJsonValue>> Result;
    for(int32 I=0;I<Count;++I) Result.Add(MakeShared<FJsonValueNumber>(Values[I]));
    return Result;
}
bool Encode(const void* Data,int64 Size,int32 W,int32 H,ERGBFormat Format,int32 Bits,TArray64<uint8>& PNG) {
    auto& Module=FModuleManager::LoadModuleChecked<IImageWrapperModule>(TEXT("ImageWrapper"));
    auto Wrapper=Module.CreateImageWrapper(EImageFormat::PNG);
    if (!Wrapper || !Wrapper->SetRaw(Data,Size,W,H,Format,Bits)) return false;
    PNG=Wrapper->GetCompressed(); return !PNG.IsEmpty();
}
bool SaveBytes(const FString& Path,const TArray64<uint8>& Data) {
    auto File=NewFile(Path); return File && Write(File.Get(),Data.GetData(),Data.Num()) && File->Close();
}
#ifdef _MSC_VER
#pragma warning(push)
// Same narrow libPNG setjmp warning treatment as UE ImageWrapper. No automatic
// C++ object with a nontrivial destructor is created across the jump below.
#pragma warning(disable:4611)
#endif
bool EncodeRGB(const TArray<uint8>& Data,int32 W,int32 H,TArray64<uint8>& PNG) {
    // UE 5.8 ImageWrapper supports RGBA/BGRA/Gray, not packed RGB. Use the
    // engine's existing libPNG simplified API; no added codec or model download.
    if (W<1 || H<1 || Data.Num()!=int64(W)*H*3) return false;
    png_structp Writer=png_create_write_struct(PNG_LIBPNG_VER_STRING,nullptr,nullptr,nullptr);
    if (!Writer) return false;
    png_infop Info=png_create_info_struct(Writer);
    if (!Info) { png_destroy_write_struct(&Writer,nullptr); return false; }
    // No C++ automatic object is constructed across libPNG's error longjmp.
    if (setjmp(png_jmpbuf(Writer))) {
        png_destroy_write_struct(&Writer,&Info); PNG.Reset(); return false;
    }
    png_set_write_fn(Writer,&PNG,[](png_structp Png,png_bytep Bytes,png_size_t Count) {
        auto* Output=static_cast<TArray64<uint8>*>(png_get_io_ptr(Png));
        Output->Append(Bytes,static_cast<int64>(Count));
    },nullptr);
    png_set_IHDR(Writer,Info,W,H,8,PNG_COLOR_TYPE_RGB,PNG_INTERLACE_NONE,
        PNG_COMPRESSION_TYPE_DEFAULT,PNG_FILTER_TYPE_DEFAULT);
    png_set_sRGB(Writer,Info,PNG_sRGB_INTENT_PERCEPTUAL);
    // Lossless local observations: level 0 avoids the measured RGB compression
    // bottleneck. Increased file size is recorded, never traded for pixels.
    png_set_compression_level(Writer,0);
    png_set_filter(Writer,PNG_FILTER_TYPE_BASE,PNG_FILTER_NONE);
    png_write_info(Writer,Info);
    for(int32 Row=0;Row<H;++Row)
        png_write_row(Writer,const_cast<png_bytep>(Data.GetData()+int64(Row)*W*3));
    png_write_end(Writer,Info);
    png_destroy_write_struct(&Writer,&Info);
    return !PNG.IsEmpty();
}
#ifdef _MSC_VER
#pragma warning(pop)
#endif
}

UContinuousSlamRecorderComponent::UContinuousSlamRecorderComponent() {
    PrimaryComponentTick.bCanEverTick=true;
    PrimaryComponentTick.bStartWithTickEnabled=false;
    PrimaryComponentTick.TickGroup=TG_PostUpdateWork;
    bAutoActivate=false;
}

bool UContinuousSlamRecorderComponent::StartContinuous(UCameraComponent* Camera,const FString& NewRoot,
    const FString& SequenceId,const FString& AttemptId,const FString& Commit,const FString& Scene,
    int32 Slots,float Hz,int32 Width,int32 Height) {
#if UE_BUILD_SHIPPING
    // Shipping show flags cannot reliably disable postprocess materials.
    return false;
#endif
    if (Running || !IsValid(Camera) || !GetOwner() || !GetWorld() || !GetWorld()->IsGameWorld()
        || Camera->GetWorld()!=GetWorld() || !IsInGameThread()
        || !Identifier(SequenceId) || !Identifier(AttemptId) || !Hex(Commit,40) || !Hex(Scene,64)
        || Slots<3 || Slots>100000 || !FMath::IsFinite(Hz) || Hz<=0
        || Width<1 || Width>8192 || Height<1 || Height>8192
        || Camera->ProjectionMode!=ECameraProjectionMode::Perspective
        || !FMath::IsFinite(Camera->FieldOfView) || Camera->FieldOfView<=1 || Camera->FieldOfView>=179
        || FPaths::IsRelative(NewRoot)) return false;
    Completed=false;
    Root=NewRoot; FPaths::NormalizeDirectoryName(Root);
    if (!SafeDirectory(Root,true) || !SafeDirectory(Root/TEXT("input"),true)
        || !SafeDirectory(Root/TEXT("input/rgb"),true) || !SafeDirectory(Root/TEXT("input/depth"),true)
        || !SafeDirectory(Root/TEXT("evaluation-raw"),true)) return false;
    Target=Camera; W=Width; H=Height; FOV=Camera->FieldOfView;
    const double Focal=W/(2.0*FMath::Tan(FMath::DegreesToRadians(double(FOV))*.5));
    FObject K=Object(); K->SetNumberField(TEXT("w"),W); K->SetNumberField(TEXT("h"),H);
    K->SetNumberField(TEXT("fx"),Focal); K->SetNumberField(TEXT("fy"),Focal);
    K->SetNumberField(TEXT("cx"),(W-1)*.5); K->SetNumberField(TEXT("cy"),(H-1)*.5);
    K->SetStringField(TEXT("distortion"),TEXT("none")); K->SetStringField(TEXT("pixel_centers"),TEXT("integer"));
    K->SetStringField(TEXT("axes"),TEXT("right_down_forward"));
    FObject D=Object(); D->SetStringField(TEXT("unit"),TEXT("millimetres"));
    D->SetStringField(TEXT("meaning"),TEXT("optical_axis")); D->SetNumberField(TEXT("maximum_valid_mm"),30000);
    D->SetStringField(TEXT("registration"),TEXT("coincident_registered"));
    const double Invalid[]={0,65535}; D->SetArrayField(TEXT("invalid_values"),Numbers(Invalid,2));
    FObject Meta=Object(); Meta->SetNumberField(TEXT("schema_version"),1);
    Meta->SetStringField(TEXT("contract"),TEXT("sitp_continuous_sensor"));
    Meta->SetStringField(TEXT("sequence_id"),SequenceId); Meta->SetStringField(TEXT("attempt_id"),AttemptId);
    Meta->SetStringField(TEXT("source_kind"),TEXT("ue_continuous"));
    Meta->SetStringField(TEXT("time_source"),TEXT("sensor_capture_monotonic"));
    Meta->SetNumberField(TEXT("expected_frames"),Slots); Meta->SetNumberField(TEXT("target_hz"),Hz);
    Meta->SetStringField(TEXT("producer_commit"),Commit); Meta->SetStringField(TEXT("scene_sha256"),Scene);
    Meta->SetStringField(TEXT("modality"),TEXT("rgbd"));
    Meta->SetObjectField(TEXT("calibration"),K); Meta->SetObjectField(TEXT("depth"),D);
    if (!SaveJson(Root/TEXT("input/sequence.json"),Meta)) return false;
    Frames=NewFile(Root/TEXT("input/frames.jsonl")); Truth=NewFile(Root/TEXT("evaluation-raw/truth.jsonl"));
    if (!Frames || !Truth) { StopContinuous(); return false; }
    RawMetadata=Object(); RawMetadata->SetNumberField(TEXT("schema_version"),1);
    RawMetadata->SetStringField(TEXT("contract"),TEXT("sitp_capture_raw"));
    for(const TCHAR* Key:{TEXT("sequence_id"),TEXT("attempt_id"),TEXT("producer_commit"),TEXT("scene_sha256")})
        RawMetadata->SetStringField(Key,Meta->GetStringField(Key));
    RawMetadata->SetNumberField(TEXT("expected_frames"),Slots);
    RawMetadata->SetStringField(TEXT("provenance"),TEXT("ue_camera_component"));
    // Both captures use the same explicit perspective matrix, static world transform,
    // synchronous game-thread rendering and one simulation tick. No control input.
    RGB=NewObject<USceneCaptureComponent2D>(GetOwner());
    Depth=NewObject<USceneCaptureComponent2D>(GetOwner());
    RGBTarget=NewObject<UTextureRenderTarget2D>(this);
    DepthTarget=NewObject<UTextureRenderTarget2D>(this);
    RGBTarget->RenderTargetFormat=RTF_RGBA8; DepthTarget->RenderTargetFormat=RTF_R32f;
    RGBTarget->bAutoGenerateMips=false; DepthTarget->bAutoGenerateMips=false;
    RGBTarget->Filter=TF_Nearest; DepthTarget->Filter=TF_Nearest;
    RGBTarget->InitCustomFormat(W,H,PF_B8G8R8A8,false);
    DepthTarget->InitCustomFormat(W,H,PF_R32_FLOAT,false);
    RGBTarget->UpdateResourceImmediate(true); DepthTarget->UpdateResourceImmediate(true);
    RGB->TextureTarget=RGBTarget; Depth->TextureTarget=DepthTarget;
    RGB->CaptureSource=SCS_FinalColorLDR; Depth->CaptureSource=SCS_SceneDepth;
    for(auto* C:{RGB.Get(),Depth.Get()}) {
        C->bCaptureEveryFrame=false; C->bCaptureOnMovement=false;
        C->bAlwaysPersistRenderingState=false;
        C->FOVAngle=FOV; C->bUseCustomProjectionMatrix=true;
        C->CustomProjectionMatrix=FReversedZPerspectiveMatrix(FMath::DegreesToRadians(double(FOV))*.5,
            double(W),double(H),double(GNearClippingPlane));
        // OnRegister -> UpdateShowFlags copies the archetype flags. Apply our
        // explicit sensor flags AFTER registration, then guard them every tick.
        C->RegisterComponent();
        C->ShowFlags.SetMotionBlur(false); C->ShowFlags.SetTemporalAA(false);
        C->ShowFlags.SetAntiAliasing(false); C->ShowFlags.SetScreenPercentage(false);
        C->ShowFlags.SetPostProcessMaterial(false);
    }
    auto& PP=RGB->PostProcessSettings; RGB->PostProcessBlendWeight=1;
    PP.bOverride_AutoExposureMethod=true; PP.AutoExposureMethod=AEM_Manual;
    PP.bOverride_AutoExposureBias=true; PP.AutoExposureBias=0;
    PP.bOverride_AutoExposureApplyPhysicalCameraExposure=true; PP.AutoExposureApplyPhysicalCameraExposure=false;
    PP.bOverride_AutoExposureBiasCurve=true; PP.AutoExposureBiasCurve=nullptr;
    PP.bOverride_MotionBlurAmount=true; PP.MotionBlurAmount=0;
    PP.bOverride_SceneFringeIntensity=true; PP.SceneFringeIntensity=0;
    Clock=MakeUnique<ContinuousSlam::AttemptClock>(Slots,Hz);
    Running=true; SetComponentTickEnabled(true); return true;
}

void UContinuousSlamRecorderComponent::TickComponent(float Delta,ELevelTick Type,FActorComponentTickFunction* Tick) {
    Super::TickComponent(Delta,Type,Tick);
    if (!Running || !Clock || !Clock->Due(FPlatformTime::Seconds())) return;
    auto Abort=[this](const TCHAR* Reason) {
        UE_LOG(LogTemp,Warning,TEXT("Continuous SLAM stopped: %s; prefix retained."),Reason);
        StopContinuous();
    };
    if (!IsValid(Target) || Target->ProjectionMode!=ECameraProjectionMode::Perspective
        || Target->FieldOfView!=FOV || RGBTarget->SizeX!=W || RGBTarget->SizeY!=H
        || DepthTarget->SizeX!=W || DepthTarget->SizeY!=H) { Abort(TEXT("camera_or_resolution_changed")); return; }
    const FMatrix FixedProjection=FReversedZPerspectiveMatrix(FMath::DegreesToRadians(double(FOV))*.5,
        double(W),double(H),double(GNearClippingPlane));
    for(auto* C:{RGB.Get(),Depth.Get()}) {
        if (!C->bUseCustomProjectionMatrix || C->CustomProjectionMatrix!=FixedProjection || C->FOVAngle!=FOV
            || C->ShowFlags.PostProcessMaterial || C->ShowFlags.TemporalAA
            || C->ShowFlags.AntiAliasing || C->ShowFlags.ScreenPercentage) { Abort(TEXT("projection_or_show_flags_changed")); return; }
    }
    if (RGB->PostProcessBlendWeight!=1 || !RGB->PostProcessSettings.bOverride_AutoExposureMethod
        || !RGB->PostProcessSettings.bOverride_AutoExposureBias
        || !RGB->PostProcessSettings.bOverride_AutoExposureApplyPhysicalCameraExposure
        || !RGB->PostProcessSettings.bOverride_AutoExposureBiasCurve
        || !RGB->PostProcessSettings.bOverride_SceneFringeIntensity
        || RGB->PostProcessSettings.AutoExposureBiasCurve!=nullptr
        || RGB->PostProcessSettings.AutoExposureMethod!=AEM_Manual
        || RGB->PostProcessSettings.AutoExposureBias!=0
        || RGB->PostProcessSettings.AutoExposureApplyPhysicalCameraExposure
        || RGB->PostProcessSettings.SceneFringeIntensity!=0
        || RGB->TextureTarget!=RGBTarget || Depth->TextureTarget!=DepthTarget
        || RGB->CaptureSource!=SCS_FinalColorLDR || Depth->CaptureSource!=SCS_SceneDepth) {
        Abort(TEXT("exposure_or_render_source_changed")); return;
    }
    const double Start=FPlatformTime::Seconds(), Sim=GetWorld()->GetTimeSeconds();
    if (!Clock->Begin(Start,Sim)) { Abort(TEXT("attempt_clock_rejected")); return; }
    const FTransform Pose=Target->GetComponentTransform();
    RGB->SetWorldLocationAndRotation(Pose.GetLocation(),Pose.GetRotation());
    Depth->SetWorldLocationAndRotation(Pose.GetLocation(),Pose.GetRotation());
    RGB->CaptureScene(); Depth->CaptureScene(); FlushRenderingCommands();
    TArray<FColor> Colors; TArray<FLinearColor> Samples;
    FReadSurfaceDataFlags ColorFlags(RCM_UNorm); ColorFlags.SetLinearToGamma(false);
    FReadSurfaceDataFlags DepthFlags(RCM_MinMax); DepthFlags.SetLinearToGamma(false);
    auto* ColorResource=RGBTarget->GameThread_GetRenderTargetResource();
    auto* DepthResource=DepthTarget->GameThread_GetRenderTargetResource();
    bool Good=ColorResource && DepthResource && ColorResource->ReadPixels(Colors,ColorFlags)
        && DepthResource->ReadLinearColorPixels(Samples,DepthFlags)
        && Colors.Num()==W*H && Samples.Num()==W*H;
    // End time is readback completion, not PNG/file encoding time.
    const double End=FPlatformTime::Seconds();
    if (!Clock->End(End)) { Abort(TEXT("readback_clock_rejected")); return; }
    FObject Row=Object(); Row->SetNumberField(TEXT("frame_id"),Clock->Slot);
    Row->SetNumberField(TEXT("t_sensor_s"),Start); Row->SetNumberField(TEXT("t_sim_s"),Sim);
    Row->SetNumberField(TEXT("capture_start_monotonic_s"),Start);
    Row->SetNumberField(TEXT("capture_end_monotonic_s"),End);
    TArray64<uint8> ColorPNG,DepthPNG; FString ColorHash,DepthHash;
    double RGBEncoded=End,DepthEncoded=End,RGBCodecStart=End,PackingMs=0;
    if (Good) {
        const double PackingStart=FPlatformTime::Seconds();
        TArray<uint8> Bytes; Bytes.SetNumUninitialized(Colors.Num()*3);
        TArray<uint16> Millimetres; Millimetres.SetNumUninitialized(Samples.Num());
        for(int32 I=0;I<Colors.Num();++I) {
            Bytes[3*I]=Colors[I].R; Bytes[3*I+1]=Colors[I].G; Bytes[3*I+2]=Colors[I].B;
            Millimetres[I]=ContinuousSlam::DepthMillimetres(Samples[I].R);
        }
        RGBCodecStart=FPlatformTime::Seconds(); PackingMs=(RGBCodecStart-PackingStart)*1000;
        Good=EncodeRGB(Bytes,W,H,ColorPNG);
        RGBEncoded=FPlatformTime::Seconds();
        Good=Good && Encode(Millimetres.GetData(),Millimetres.Num()*sizeof(uint16),W,H,ERGBFormat::Gray,16,DepthPNG);
        DepthEncoded=FPlatformTime::Seconds();
        Good=Good && Hash(ColorPNG.GetData(),ColorPNG.Num(),ColorHash)
            && Hash(DepthPNG.GetData(),DepthPNG.Num(),DepthHash);
    }
    const double Encoded=FPlatformTime::Seconds();
    // Failure before publication is a dropped observed attempt. A partial disk write
    // remains as evidence and aborts the prefix; it is never deleted to pass intake.
    bool DiskFailure=false;
    if (Good) {
        const FString Name=FString::Printf(TEXT("frame_%06d.png"),Clock->Slot);
        if (!SaveBytes(Root/TEXT("input/rgb")/Name,ColorPNG)
            || !SaveBytes(Root/TEXT("input/depth")/Name,DepthPNG)) {
            Good=false; DiskFailure=true;
        }
    }
    const double ImagesSaved=FPlatformTime::Seconds();
    if (Good) {
        Row->SetStringField(TEXT("status"),TEXT("captured")); Null(Row,TEXT("failure_reason"));
        Row->SetNumberField(TEXT("rgb_t_sim_s"),Sim); Row->SetNumberField(TEXT("depth_t_sim_s"),Sim);
        Row->SetStringField(TEXT("rgb_sha256"),ColorHash); Row->SetStringField(TEXT("depth_sha256"),DepthHash);
    } else {
        Row->SetStringField(TEXT("status"),TEXT("dropped"));
        Row->SetStringField(TEXT("failure_reason"),DiskFailure?TEXT("partial_disk_write"):
            TEXT("readback_encode_or_hash_failed"));
        for(const TCHAR* Key:{TEXT("rgb_t_sim_s"),TEXT("depth_t_sim_s"),TEXT("rgb_sha256"),TEXT("depth_sha256")}) Null(Row,Key);
    }
    FObject Raw=Object(); Raw->SetNumberField(TEXT("frame_id"),Clock->Slot); Raw->SetNumberField(TEXT("t_sensor_s"),Start);
    const FVector P=Pose.GetLocation(); const FQuat Q=Pose.GetRotation();
    const FVector X=Q.GetAxisX(),Y=Q.GetAxisY(),Z=Q.GetAxisZ();
    // Row-major matrix with local-axis vectors as columns; camera, never capsule.
    const double R[]={X.X,Y.X,Z.X,X.Y,Y.Y,Z.Y,X.Z,Y.Z,Z.Z}, T[]={P.X,P.Y,P.Z};
    Raw->SetArrayField(TEXT("ue_rotation"),Numbers(R,9)); Raw->SetArrayField(TEXT("ue_translation_cm"),Numbers(T,3));
    if (!Json(Frames.Get(),Row) || !Json(Truth.Get(),Raw)) { StopContinuous(); return; }
    const double RowsSaved=FPlatformTime::Seconds();
    if (FParse::Param(FCommandLine::Get(),TEXT("SITPContinuousProfile"))) {
        UE_LOG(LogTemp,Display,TEXT("SITP capture profile slot=%d readback_ms=%.3f encode_hash_ms=%.3f image_write_ms=%.3f row_write_ms=%.3f total_ms=%.3f rgb_encode_ms=%.3f depth_encode_ms=%.3f hash_ms=%.3f pack_quantize_ms=%.3f rgb_codec_ms=%.3f"),
            Clock->Slot,(End-Start)*1000,(Encoded-End)*1000,(ImagesSaved-Encoded)*1000,
            (RowsSaved-ImagesSaved)*1000,(RowsSaved-Start)*1000,
            (RGBEncoded-End)*1000,(DepthEncoded-RGBEncoded)*1000,(Encoded-DepthEncoded)*1000,
            PackingMs,(RGBEncoded-RGBCodecStart)*1000);
    }
    if (DiskFailure) { StopContinuous(); return; }
    if (Clock->Complete()) { Completed=CompleteCapture(); StopContinuous(); }
}

bool UContinuousSlamRecorderComponent::CompleteCapture() {
    if (!Frames || !Truth) return false;
    const bool FramesClosed=Frames->Close(),TruthClosed=Truth->Close();
    Frames.Reset(); Truth.Reset();
    if (!FramesClosed || !TruthClosed) return false;
    FString SequenceHash,FramesHash;
    if (!FileHash(Root/TEXT("input/sequence.json"),SequenceHash)
        || !FileHash(Root/TEXT("input/frames.jsonl"),FramesHash)) return false;
    RawMetadata->SetBoolField(TEXT("complete"),true);
    RawMetadata->SetStringField(TEXT("sequence_sha256"),SequenceHash);
    RawMetadata->SetStringField(TEXT("frames_sha256"),FramesHash);
    return SaveJson(Root/TEXT("evaluation-raw/capture.json"),RawMetadata);
}
void UContinuousSlamRecorderComponent::StopContinuous() {
    Running=false; SetComponentTickEnabled(false);
    if (Frames) { Frames->Close(); Frames.Reset(); }
    if (Truth) { Truth->Close(); Truth.Reset(); }
    if (RGB) { RGB->DestroyComponent(); RGB=nullptr; }
    if (Depth) { Depth->DestroyComponent(); Depth=nullptr; }
    Clock.Reset();
}
void UContinuousSlamRecorderComponent::EndPlay(const EEndPlayReason::Type Reason) {
    StopContinuous(); Super::EndPlay(Reason);
}
