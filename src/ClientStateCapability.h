#ifndef ClientStateCapability_INCLUDE_H
#define ClientStateCapability_INCLUDE_H

class ClientStateCapability
{
private:
    GLenum enum_;

public:
    explicit ClientStateCapability(GLenum enm) : enum_(enm) 
    {
        glEnableClientState(enum_);
    }

    ~ClientStateCapability() 
    {
        glDisableClientState(enum_);
    }
};

#endif // ClientStateCapability_INCLUDE_H