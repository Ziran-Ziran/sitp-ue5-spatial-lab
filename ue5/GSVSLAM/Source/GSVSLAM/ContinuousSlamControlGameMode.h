#pragma once
#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "ContinuousSlamControlGameMode.generated.h"

class ACameraActor;
class UContinuousSlamRecorderComponent;
class FJsonObject;

/** Opt-in built-in primitive control, never a natural-scene/SLAM benchmark. */
UCLASS()
class GSVSLAM_API AContinuousSlamControlGameMode : public AGameModeBase
{
    GENERATED_BODY()
public:
    AContinuousSlamControlGameMode();
    virtual void BeginPlay() override;
    virtual void Tick(float DeltaSeconds) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
private:
    UPROPERTY(Transient) TObjectPtr<ACameraActor> ControlCamera;
    UPROPERTY(Transient) TObjectPtr<UContinuousSlamRecorderComponent> Recorder;
    TSharedPtr<FJsonObject> Config;
    FString NewRoot;
    double BeginWall=0;
    double BeginSimulation=0;
    bool Armed=false, Started=false, Exiting=false;
    bool BuildControlScene();
    bool StartCapture();
    void Finish(uint8 Status);
};
