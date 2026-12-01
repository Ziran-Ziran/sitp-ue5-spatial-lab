#pragma once
#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "ContinuousSlamCore.h"
#include "ContinuousSlamRecorderComponent.generated.h"

class UCameraComponent;
class USceneCaptureComponent2D;
class UTextureRenderTarget2D;

/** Independent continuous sensor producer. No BeginPlay/autostart/console hook. */
UCLASS(ClassGroup=(Capture), meta=(BlueprintSpawnableComponent))
class GSVSLAM_API UContinuousSlamRecorderComponent : public UActorComponent
{
    GENERATED_BODY()
public:
    UContinuousSlamRecorderComponent();
    /** Root must be a NEW absolute directory under an existing safe parent.
     * Identity hashes are supplied by the operator, never guessed from another checkout. */
    UFUNCTION(BlueprintCallable, Category="Continuous SLAM")
    bool StartContinuous(UCameraComponent* Camera, const FString& NewRoot,
        const FString& SequenceId, const FString& AttemptId, const FString& ProducerCommit,
        const FString& SceneSHA256, int32 Slots=300, float Hz=10, int32 Width=640, int32 Height=480);
    UFUNCTION(BlueprintCallable, Category="Continuous SLAM")
    void StopContinuous();
    bool IsCaptureComplete() const { return Completed; }
    bool IsRecording() const { return Running; }
    virtual void TickComponent(float Delta, ELevelTick Type, FActorComponentTickFunction* Tick) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
private:
    UPROPERTY(Transient) TObjectPtr<UCameraComponent> Target;
    UPROPERTY(Transient) TObjectPtr<USceneCaptureComponent2D> RGB;
    UPROPERTY(Transient) TObjectPtr<USceneCaptureComponent2D> Depth;
    UPROPERTY(Transient) TObjectPtr<UTextureRenderTarget2D> RGBTarget;
    UPROPERTY(Transient) TObjectPtr<UTextureRenderTarget2D> DepthTarget;
    TUniquePtr<ContinuousSlam::AttemptClock> Clock;
    TUniquePtr<FArchive> Frames, Truth;
    TSharedPtr<class FJsonObject> RawMetadata;
    FString Root;
    int32 W=0,H=0;
    float FOV=0;
    bool Running=false;
    bool Completed=false;
    bool CompleteCapture();
};
